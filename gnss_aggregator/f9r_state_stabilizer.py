#!/usr/bin/env python3
import math
import time
import os
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Bool, Float32
from f9r_state_interfaces.msg import F9RState


def wrap_deg(a: float) -> float:
    """[-180, 180)"""
    a = (a + 180.0) % 360.0 - 180.0
    return a


def ang_diff_deg(a: float, b: float) -> float:
    """a - b on circle in [-180,180)"""
    return wrap_deg(a - b)


def ang_lerp_deg(a: float, b: float, alpha: float) -> float:
    """circular interpolation a->b"""
    d = ang_diff_deg(b, a)
    return wrap_deg(a + alpha * d)


class F9RYawStabilizer(Node):
    """
    Стабилизация yaw:
    - валидность по порогам скорости и yaw_acc;
    - EMA сглаживание;
    - hold «последнего хорошего» yaw на стоянках;
    - seed (param/topic/file) + hold на старте;
    - бесконечный hold до первой валидации (hold_until_first_valid) и/или всегда (hold_timeout<=0).
    """

    def __init__(self):
        super().__init__("f9r_state_stabilizer")

        # --- параметры ---
        self.declare_parameter("in_topic", "/gps_f9r/state")
        self.declare_parameter("out_topic", "/gps_f9r/state_stable")
        self.declare_parameter("flag_topic", "/gps_f9r/yaw_is_held")

        self.declare_parameter("min_speed_for_yaw", 0.50)  # м/с
        self.declare_parameter("release_speed", 0.30)      # м/с (гистерезис)
        self.declare_parameter("max_yaw_acc_deg", 15.0)    # град
        self.declare_parameter("hold_timeout_sec", 120.0)  # сек; <=0 → бесконечно
        self.declare_parameter("ema_alpha", 0.25)          # 0..1

        # hold режимы
        self.declare_parameter("hold_on_start", True)
        self.declare_parameter("hold_until_first_valid", True)  # бесконечный hold до первой валидности

        # seed
        self.declare_parameter("seed_yaw_deg", float("nan"))
        self.declare_parameter("seed_file", "/var/lib/gnss/yaw_seed.txt")
        self.declare_parameter("persist_last_good", True)

        in_topic = self.get_parameter("in_topic").get_parameter_value().string_value
        out_topic = self.get_parameter("out_topic").get_parameter_value().string_value
        flag_topic = self.get_parameter("flag_topic").get_parameter_value().string_value

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.sub = self.create_subscription(F9RState, in_topic, self._on_state, qos)
        self.pub = self.create_publisher(F9RState, out_topic, qos)
        self.pub_flag = self.create_publisher(Bool, flag_topic, qos)
        self.create_subscription(Float32, "/gps_f9r/seed_yaw_deg", self._on_seed_msg, 1)

        # внутреннее состояние
        self.min_speed_for_yaw = float(self.get_parameter("min_speed_for_yaw").value)
        self.release_speed = float(self.get_parameter("release_speed").value)
        self.max_yaw_acc_deg = float(self.get_parameter("max_yaw_acc_deg").value)
        self.hold_timeout_sec = float(self.get_parameter("hold_timeout_sec").value)
        self.ema_alpha = float(self.get_parameter("ema_alpha").value)

        self._yaw_ema: Optional[float] = None
        self._last_good_yaw: Optional[float] = None
        self._last_good_acc: Optional[float] = None
        self._last_good_ts: float = 0.0  # монотоник, когда видели валидный yaw
        self._holding: bool = False
        self._valid_now: bool = False

        # загрузить seed из файла/параметра
        self._try_load_seed()

        self.get_logger().info(
            f"F9R yaw stabilizer: in='{in_topic}', out='{out_topic}', flag='{flag_topic}' | "
            f"min_speed={self.min_speed_for_yaw} m/s, max_yaw_acc={self.max_yaw_acc_deg} deg, "
            f"hold_timeout={self.hold_timeout_sec}s, ema_alpha={self.ema_alpha}"
        )

    # --- SEED API ----
    def _on_seed_msg(self, m: Float32):
        self._apply_seed(float(m.data), source="topic")

    def _apply_seed(self, yaw_deg: float, source="param/file"):
        y = wrap_deg(yaw_deg)
        self._yaw_ema = y
        self._last_good_yaw = y
        self._last_good_acc = 15.0
        self._last_good_ts = time.monotonic()
        self._holding = True
        self.get_logger().info(f"Seed yaw set to {y:.2f}° ({source})")

    def _try_load_seed(self):
        sf = self.get_parameter("seed_file").get_parameter_value().string_value
        # из файла
        try:
            with open(sf, "r") as f:
                y = float(f.read().strip())
            self._apply_seed(y, source="file")
            return
        except Exception:
            pass
        # из параметра
        y = float(self.get_parameter("seed_yaw_deg").value)
        if not math.isnan(y):
            self._apply_seed(y, source="param")

    # --- VALIDATION ---
    def _is_valid_yaw(self, speed_mps: float, yaw_acc_deg: float) -> bool:
        # порог с гистерезисом по скорости
        thr = self.release_speed if self._valid_now else self.min_speed_for_yaw
        speed_ok = speed_mps >= thr
        acc_ok = yaw_acc_deg <= self.max_yaw_acc_deg
        return bool(speed_ok and acc_ok)

    # --- CALLBACK ---
    def _on_state(self, msg: F9RState):
        now = time.monotonic()
        holding_now = False

        yaw_raw = float(msg.yaw_deg)
        yaw_acc = float(msg.yaw_acc_deg)
        speed = float(msg.speed_mps)

        valid = self._is_valid_yaw(speed, yaw_acc)

        # рассчитанные режимы hold
        first_valid_seen = (self._last_good_ts > 0.0)
        hold_until_first_valid = bool(self.get_parameter("hold_until_first_valid").value)
        infinite_hold = (self.hold_timeout_sec <= 0.0)

        def hold_allowed(ts_now: float) -> bool:
            if infinite_hold:
                return True
            if hold_until_first_valid and not first_valid_seen:
                return True
            # обычный таймаут после первой валидности
            return (ts_now - self._last_good_ts) <= self.hold_timeout_sec

        # HOLD на старте, если ещё ни разу не было валидного yaw
        if (self._last_good_yaw is None) and bool(self.get_parameter("hold_on_start").value):
            if self._yaw_ema is None:
                self._apply_seed(yaw_raw, source="first_msg")
            out = self._build_out(msg,
                                  yaw_deg=(self._last_good_yaw % 360.0),
                                  yaw_acc_deg=self._last_good_acc if self._last_good_acc is not None else yaw_acc)
            holding_now = True
            self._publish(out, holding_now)
            return

        # Основной режим
        if valid:
            if self._yaw_ema is None:
                self._yaw_ema = wrap_deg(yaw_raw)
            else:
                self._yaw_ema = ang_lerp_deg(self._yaw_ema, yaw_raw, self.ema_alpha)

            self._last_good_yaw = self._yaw_ema
            self._last_good_acc = yaw_acc
            self._last_good_ts = now
            self._valid_now = True

            holding_now = False
            out_yaw = self._yaw_ema
            out_acc = yaw_acc

            # опционально сохраняем seed
            if bool(self.get_parameter("persist_last_good").value):
                try:
                    sf = self.get_parameter("seed_file").get_parameter_value().string_value
                    os.makedirs(os.path.dirname(sf), exist_ok=True)
                    with open(sf, "w") as f:
                        f.write(f"{wrap_deg(out_yaw):.6f}\n")
                except Exception as e:
                    self.get_logger().warn(f"Persist seed failed: {e}")

        else:
            self._valid_now = False
            if (self._last_good_yaw is not None) and hold_allowed(now):
                holding_now = True
                out_yaw = self._last_good_yaw
                out_acc = self._last_good_acc if self._last_good_acc is not None else yaw_acc
            else:
                holding_now = False
                out_yaw = yaw_raw
                out_acc = yaw_acc

        out = self._build_out(msg,
                              yaw_deg=(wrap_deg(out_yaw) % 360.0),
                              yaw_acc_deg=float(out_acc))
        self._publish(out, holding_now)

    # --- helpers ---
    def _build_out(self, msg: F9RState, yaw_deg: float, yaw_acc_deg: float) -> F9RState:
        out = F9RState()
        out.header = msg.header
        out.latitude_deg = msg.latitude_deg
        out.longitude_deg = msg.longitude_deg
        out.height_m = msg.height_m
        out.h_msl_m = msg.h_msl_m
        out.vel_n_mps = msg.vel_n_mps
        out.vel_e_mps = msg.vel_e_mps
        out.vel_d_mps = msg.vel_d_mps
        out.speed_mps = msg.speed_mps
        out.yaw_deg = yaw_deg
        out.pitch_deg = msg.pitch_deg
        out.roll_deg = msg.roll_deg
        out.yaw_acc_deg = yaw_acc_deg
        out.h_acc_m = msg.h_acc_m
        out.v_acc_m = msg.v_acc_m
        out.fix_type = msg.fix_type
        out.diff_soln = msg.diff_soln
        out.carr_soln = msg.carr_soln
        out.num_sv = msg.num_sv
        return out

    def _publish(self, msg: F9RState, holding_now: bool):
        self._holding = holding_now
        self.pub.publish(msg)
        self.pub_flag.publish(Bool(data=holding_now))


def main():
    rclpy.init()
    node = F9RYawStabilizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
