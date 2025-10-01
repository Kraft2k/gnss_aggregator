#!/usr/bin/env python3
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Bool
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
    Берём входной F9RState, проверяем «валидность yaw» по порогам скорости и yaw_acc,
    когда валидно — обновляем EMA и «последний хороший yaw»,
    когда не валидно — удерживаем последний хороший yaw до таймаута.
    """

    def __init__(self):
        super().__init__("f9r_state_stabilizer")

        # --- Параметры (можно перезадавать в launch) ---
        self.declare_parameter("in_topic", "/gps_f9r/state")
        self.declare_parameter("out_topic", "/gps_f9r/state_stable")
        self.declare_parameter("flag_topic", "/gps_f9r/yaw_is_held")

        self.declare_parameter("min_speed_for_yaw", 0.50)     # м/с — порог валидности
        self.declare_parameter("release_speed", 0.30)         # м/с — гистерезис
        self.declare_parameter("max_yaw_acc_deg", 15.0)       # град — максимум допустимой неопределённости
        self.declare_parameter("hold_timeout_sec", 120.0)     # сек — как долго держим последний yaw
        self.declare_parameter("ema_alpha", 0.25)             # сглаживание yaw при валидности [0..1]

        in_topic   = self.get_parameter("in_topic").get_parameter_value().string_value
        out_topic  = self.get_parameter("out_topic").get_parameter_value().string_value
        flag_topic = self.get_parameter("flag_topic").get_parameter_value().string_value

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

        self.sub = self.create_subscription(F9RState, in_topic, self._on_state, qos)
        self.pub = self.create_publisher(F9RState, out_topic, qos)
        self.pub_flag = self.create_publisher(Bool, flag_topic, qos)

        # Внутреннее состояние
        self.min_speed_for_yaw = float(self.get_parameter("min_speed_for_yaw").value)
        self.release_speed     = float(self.get_parameter("release_speed").value)
        self.max_yaw_acc_deg   = float(self.get_parameter("max_yaw_acc_deg").value)
        self.hold_timeout_sec  = float(self.get_parameter("hold_timeout_sec").value)
        self.ema_alpha         = float(self.get_parameter("ema_alpha").value)

        self._yaw_ema: Optional[float] = None
        self._last_good_yaw: Optional[float] = None
        self._last_good_acc: Optional[float] = None
        self._last_good_ts: float = 0.0
        self._holding: bool = False
        self._valid_now: bool = False

        self.get_logger().info(
            f"F9R yaw stabilizer: in='{in_topic}', out='{out_topic}', flag='{flag_topic}' | "
            f"min_speed={self.min_speed_for_yaw} m/s, max_yaw_acc={self.max_yaw_acc_deg} deg, "
            f"hold_timeout={self.hold_timeout_sec}s, ema_alpha={self.ema_alpha}"
        )

    def _is_valid_yaw(self, speed_mps: float, yaw_acc_deg: float) -> bool:
        # порог с гистерезисом: когда уже валидно — падаем до release_speed, чтобы не «дребезжало»
        speed_ok = speed_mps >= (self.release_speed if self._valid_now else self.min_speed_for_yaw)
        acc_ok = yaw_acc_deg <= self.max_yaw_acc_deg
        return bool(speed_ok and acc_ok)

    def _on_state(self, msg: F9RState):
        now = time.monotonic()

        yaw_raw = float(msg.yaw_deg)
        yaw_acc = float(msg.yaw_acc_deg)
        speed   = float(msg.speed_mps)

        # проверяем валидность текущего yaw
        valid = self._is_valid_yaw(speed, yaw_acc)

        if valid:
            # обновляем EMA по кругу
            if self._yaw_ema is None:
                self._yaw_ema = wrap_deg(yaw_raw)
            else:
                self._yaw_ema = ang_lerp_deg(self._yaw_ema, yaw_raw, self.ema_alpha)

            # фиксируем «последний хороший»
            self._last_good_yaw = self._yaw_ema
            self._last_good_acc = yaw_acc
            self._last_good_ts  = now
            self._holding = False
            self._valid_now = True
            out_yaw = self._yaw_ema
            out_acc = yaw_acc  # отдаём реальную оценку
        else:
            self._valid_now = False
            # решаем — держим ли, и сколько
            if self._last_good_yaw is not None and (now - self._last_good_ts) <= self.hold_timeout_sec:
                self._holding = True
                out_yaw = self._last_good_yaw
                # аккуратнее с acc: когда держим, оставим «последний хороший» (более полезно, чем 180)
                out_acc = self._last_good_acc if self._last_good_acc is not None else yaw_acc
            else:
                # давно не было хорошего yaw — отдаём как есть (может быть «180»)
                self._holding = False
                out_yaw = yaw_raw
                out_acc = yaw_acc

        # публикуем F9RState с модифицированным yaw/acc, остальное — как есть
        out = F9RState()
        out.header      = msg.header
        out.latitude_deg  = msg.latitude_deg
        out.longitude_deg = msg.longitude_deg
        out.height_m      = msg.height_m
        out.h_msl_m       = msg.h_msl_m
        out.vel_n_mps     = msg.vel_n_mps
        out.vel_e_mps     = msg.vel_e_mps
        out.vel_d_mps     = msg.vel_d_mps
        out.speed_mps     = msg.speed_mps

        out.yaw_deg     = wrap_deg(out_yaw) % 360.0  # если твой потребитель ждёт [0..360)
        out.pitch_deg   = msg.pitch_deg
        out.roll_deg    = msg.roll_deg
        out.yaw_acc_deg = float(out_acc)

        out.h_acc_m     = msg.h_acc_m
        out.v_acc_m     = msg.v_acc_m
        out.fix_type    = msg.fix_type
        out.diff_soln   = msg.diff_soln
        out.carr_soln   = msg.carr_soln
        out.num_sv      = msg.num_sv
    
        self.pub.publish(out)

        # побочно публикуем флаг «удерживаем yaw?»
        flag = Bool()
        flag.data = self._holding
        self.pub_flag.publish(flag)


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
