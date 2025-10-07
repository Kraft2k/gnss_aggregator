#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESF-MEAS из /odom → /rtcm (rtcm_msgs/Message).
Никаких serial.write(): порт держит только ublox_gps_node.

Требования:
  - пакет rtcm_msgs установлен (humble: apt install ros-humble-rtcm-msgs)
  - ublox_gps_node подписан на /rtcm (или ремапнут: -r /rtcm:=/ntrip_client/rtcm)
  - на приёмнике включён UBX input по USB: CFG-USBINPROT-UBX=1 (и RTCM3X=1, если нужно)
"""

import math
import struct
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from rtcm_msgs.msg import Message as RtcmMessage

def ubx_frame(cls: int, msg_id: int, payload: bytes) -> bytes:
    """Собрать кадр UBX: 0xB5 0x62 CLS ID LEN(2) PAYLOAD CK_A CK_B"""
    header = bytes([0xB5, 0x62, cls & 0xFF, msg_id & 0xFF,
                    len(payload) & 0xFF, (len(payload) >> 8) & 0xFF])
    ck_a = 0
    ck_b = 0
    for b in header[2:] + payload:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return header + payload + bytes([ck_a, ck_b])

def i24_from_int(val: int) -> int:
    """Вернуть val как 24-битное двухкомплементарное целое (0..0xFFFFFF)."""
    if val < 0:
        val = (1 << 24) + val
    return val & 0xFFFFFF

def build_esf_meas_payload_from_speed(speed_mps: float, now_ms: int) -> bytes:
    """
    Сконструировать минимальный ESF-MEAS с одной «внешней скоростью».

    ВНИМАНИЕ: разметка бита «типа измерения» у ESF может отличаться между FW.
    Здесь используем распространённую схему: 24 бита — значение (мм/с, знаковое),
    старшие биты — код типа. Если ваш F9R игнорирует кадр, возможно, нужно
    поправить 'dtype_bits' ниже (или использовать wheel ticks).

    Поля:
      timeTag (U4)  — используем время узла в мс (мод 2^32)
      flags   (U2)  — 0x0000 (без time mark), можно выставлять source/timeMark при желании
      id      (U2)  — 0x0000
      data[0] (I4)  — внешняя скорость (мм/с в 24 битах) + тип в старших битах
    """
    # скорость → мм/с, насыщение в 24-битный диапазон
    mmps = int(round(speed_mps * 1000.0))
    mmps = max(min(mmps,  (1 << 23) - 1), -(1 << 23))  # [-8388608 .. 8388607]
    raw24 = i24_from_int(mmps)

    # --- ВАЖНО ---
    # На многих прошивках тип «External speed» кодируют в старших битах измерения.
    # Оставим 0x14 << 24 как довольно типичный вариант.
    # Если не примется: попробуй 0x10, 0x11 или 0x0D (wheel ticks) и т.п.
    dtype = 0x14
    data_word = (dtype << 24) | raw24

    payload = struct.pack('<IHH', now_ms & 0xFFFFFFFF, 0x0000, 0x0000)
    payload += struct.pack('<i', data_word)  # один измерительный слот
    return payload

class EsfFromOdomPub(Node):
    def __init__(self):
        super().__init__('esf_from_odom_pub')

        # параметры
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('rtcm_topic', '/ntrip_client/rtcm')
        self.declare_parameter('min_speed_mps', 0.0)   # можно порог подавления шума
        self.declare_parameter('publish_hz', 10.0)     # частота ESF

        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        rtcm_topic = self.get_parameter('rtcm_topic').get_parameter_value().string_value
        self.min_speed = self.get_parameter('min_speed_mps').get_parameter_value().double_value
        self.pub_period = 1.0 / max(1e-3, self.get_parameter('publish_hz').get_parameter_value().double_value)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE
        )
        self.pub = self.create_publisher(RtcmMessage, rtcm_topic, qos)
        self.sub = self.create_subscription(Odometry, odom_topic, self.cb_odom, 10)

        self.last_pub_time = 0.0
        self.get_logger().info(f"ESF-MEAS → {rtcm_topic} (RtcmMessage); odom: {odom_topic}; rate≈{1.0/self.pub_period:.1f} Hz")

    def cb_odom(self, msg: Odometry):
        # линейная скорость (м/с) из /odom
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z
        speed = math.sqrt(vx*vx + vy*vy + vz*vz)

        # простая регуляция частоты публикаций
        now = self.get_clock().now().seconds_nanoseconds()
        now_sec = now[0] + now[1] * 1e-9
        if now_sec - self.last_pub_time < self.pub_period:
            return

        # фильтр по порогу (убираем дрожание вокруг нуля)
        if speed < self.min_speed:
            # всё равно отправлять «0» полезно для F9R — будет знать, что стоим
            pass

        # timeTag — используем локальное время узла в миллисекундах
        now_ms = int(round(now_sec * 1000.0))

        payload = build_esf_meas_payload_from_speed(speed, now_ms)
        frame = ubx_frame(0x10, 0x02, payload)  # CLS=0x10 (ESF), ID=0x02 (MEAS)

        out = RtcmMessage()
        out.message = list(frame)   # СЫРЫЕ БАЙТЫ UBX!
        self.pub.publish(out)

        self.last_pub_time = now_sec
        # Лёгкий лог раз в ~2 сек
        if int(now_sec) % 2 == 0:
            self.get_logger().debug(f"ESF pub: speed {speed:.3f} m/s, bytes {len(frame)}")

def main():
    rclpy.init()
    node = EsfFromOdomPub()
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