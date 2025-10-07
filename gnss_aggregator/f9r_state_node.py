#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from typing import Optional
from std_msgs.msg import Header
from ublox_msgs.msg import NavPVT, NavATT
from f9r_state_interfaces.msg import F9RState

def deg1e7_to_deg(x: int) -> float: return float(x) / 1e7
def mm_to_m(x: int) -> float: return float(x) / 1000.0
def deg1e5_to_deg(x: int) -> float: return float(x) / 1e5

def pick_attr(msg, *names, default=None):
    for n in names:
        if hasattr(msg, n):
            return getattr(msg, n)
    return default

class F9RStateNode(Node):
    def __init__(self):
        super().__init__('f9r_state_node')

        # params
        self.declare_parameter('frame_id', 'gps')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('att_max_yaw_acc_deg', 3.0)  # Порог точности yaw (градусы)

        self.frame_id = self.get_parameter('frame_id').value
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.att_max_yaw_acc_deg = float(self.get_parameter('att_max_yaw_acc_deg').value)
        self.att_max_yaw_acc_raw = int(self.att_max_yaw_acc_deg * 1e5)  # сравниваем в шкале deg/1e-5

        period = 1.0 / max(0.1, rate)

        # io
        self.navpvt_sub = self.create_subscription(NavPVT, '/ublox_gps_node/navpvt', self.on_navpvt, 10)
        self.navatt_sub = self.create_subscription(NavATT, '/navatt', self.on_navatt, 10)
        self.pub = self.create_publisher(F9RState, 'gps_f9r/state', 10)

        # state
        self.last_navpvt: Optional[NavPVT] = None
        self.last_navatt: Optional[NavATT] = None

        # timer
        self.timer = self.create_timer(period, self.on_timer)
        self.get_logger().info(
            f'F9RStateNode publishing at {1.0/period:.2f} Hz, ATT yaw acc threshold = {self.att_max_yaw_acc_deg:.2f}°'
        )

    def on_navpvt(self, msg: NavPVT):
        self.last_navpvt = msg

    def on_navatt(self, msg: NavATT):
        self.last_navatt = msg

    @staticmethod
    def _diff_soln(flags: int) -> bool:
        return bool(flags & (1 << 1))

    @staticmethod
    def _carr_soln(flags2: int) -> int:
        return (flags2 >> 6) & 0x3

    def on_timer(self):
        if self.last_navpvt is None:
            return

        pvt = self.last_navpvt
        att = self.last_navatt

        out = F9RState()
        out.header = Header()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id

        # PVT kinematics/pos
        out.latitude_deg  = deg1e7_to_deg(pvt.lat)
        out.longitude_deg = deg1e7_to_deg(pvt.lon)
        out.height_m = mm_to_m(pvt.height)
        out.h_msl_m  = mm_to_m(pvt.h_msl)
        out.vel_n_mps = mm_to_m(pvt.vel_n)
        out.vel_e_mps = mm_to_m(pvt.vel_e)
        out.vel_d_mps = mm_to_m(pvt.vel_d)
        out.speed_mps  = mm_to_m(pvt.g_speed)
        out.h_acc_m = mm_to_m(pvt.h_acc)
        out.v_acc_m = mm_to_m(pvt.v_acc)
        out.fix_type  = pvt.fix_type
        out.diff_soln = self._diff_soln(pvt.flags)
        out.carr_soln = self._carr_soln(pvt.flags2)
        out.num_sv    = pvt.num_sv

        # ---- Выбор источника ориентации с порогом точности ----
        use_att = False
        acc_heading_raw = None

        if att is not None:
            acc_heading_raw = pick_attr(att, "acc_heading", "heading_acc", "accHeading", "head_acc", default=0)
            # acc == 0 трактуем как "нет данных"; используем ATT только если 0 < acc <= порога
            if acc_heading_raw and acc_heading_raw <= self.att_max_yaw_acc_raw:
                use_att = True

        if use_att:
            # надёжный ATT
            out.yaw_deg   = deg1e5_to_deg(att.heading)
            out.pitch_deg = deg1e5_to_deg(att.pitch)
            out.roll_deg  = deg1e5_to_deg(att.roll)
            out.yaw_acc_deg = deg1e5_to_deg(acc_heading_raw)
        else:
            # fallback на PVT course over ground (менее стабильно на малых скоростях)
            out.yaw_deg   = deg1e5_to_deg(pvt.heading)
            out.pitch_deg = 0.0
            out.roll_deg  = 0.0
            # можно попытаться взять точность из PVT, если поле есть:
            pvt_head_acc = pick_attr(pvt, "head_acc", "acc_heading", "accHeading", default=None)
            out.yaw_acc_deg = deg1e5_to_deg(pvt_head_acc) if pvt_head_acc else 180.0

        self.pub.publish(out)

def main():
    rclpy.init()
    node = F9RStateNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()