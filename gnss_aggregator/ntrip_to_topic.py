#!/usr/bin/env python3
import argparse, base64, socket, sys, threading, time, os
from datetime import datetime
import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rtcm_msgs.msg import Message as RtcmMessage


def nmea_gga_from_fixed(lat_deg=None, lon_deg=None, alt_m=None):
    if lat_deg is None or lon_deg is None:
        return None
    def dm(x):
        s = 1 if x >= 0 else -1
        x = abs(x); d = int(x); m = (x - d) * 60.0
        return s, d, m
    ls, ld, lm = dm(lat_deg)
    es, ed, em = dm(lon_deg)
    lat_ns = 'N' if ls >= 0 else 'S'
    lon_ew = 'E' if es >= 0 else 'W'
    lat_field = f"{ld:02d}{lm:07.4f}"
    lon_field = f"{ed:03d}{em:07.4f}"
    now = datetime.utcnow()
    tfield = f"{now:%H%M%S}.00"
    alt_m = 0.0 if alt_m is None else float(alt_m)
    gga = f"GPGGA,{tfield},{lat_field},{lat_ns},{lon_field},{lon_ew},1,12,1.0,{alt_m:.1f},M,0.0,M,,"
    cs = 0
    for ch in gga:
        cs ^= ord(ch)
    return f"${gga}*{cs:02X}\r\n"

class NtripToTopic(Node):
    def __init__(self, args):
        super().__init__('ntrip_to_topic')

        qos = QoSProfile(
            depth=args.qos_depth,
            reliability=ReliabilityPolicy.BEST_EFFORT if args.best_effort else ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.pub = self.create_publisher(RtcmMessage, args.topic, qos)
        self.get_logger().info(
            f"Publish RTCM → {args.topic} | QoS: "
            f"{'BEST_EFFORT' if args.best_effort else 'RELIABLE'}, depth={args.qos_depth}"
        )

        # NTRIP settings
        self.caster = args.caster
        self.port = args.port
        self.mount = args.mount.lstrip('/')
        self.user = args.user
        self.password = args.password
        self.http10 = args.http10

        # Runtime
        self.chunk = args.chunk
        self.reconnect_delay = args.reconnect
        self.send_gga = args.send_gga
        self.gga_period = args.gga_period
        self.gga_lat = args.gga_lat
        self.gga_lon = args.gga_lon
        self.gga_alt = args.gga_alt

        self._stop = threading.Event()
        self._sock = None
        self._bytes_total = 0

        self._th = threading.Thread(target=self._run_loop, daemon=True)
        self._th.start()

        self.create_timer(5.0, self._stats_tick)
        if self.send_gga:
            self.create_timer(self.gga_period, self._send_gga_tick)

    def _stats_tick(self):
        self.get_logger().info(f"RX total: {self._bytes_total} bytes")

    def _http_req(self):
        auth = base64.b64encode(f"{self.user}:{self.password}".encode()).decode()
        if self.http10:
            return (f"GET /{self.mount} HTTP/1.0\r\n"
                    f"User-Agent: NTRIP\r\n"
                    f"Authorization: Basic {auth}\r\n"
                    f"Accept: */*\r\n\r\n").encode()
        else:
            return (f"GET /{self.mount} HTTP/1.1\r\n"
                    f"Host: {self.caster}:{self.port}\r\n"
                    f"Ntrip-Version: Ntrip/2.0\r\n"
                    f"User-Agent: NTRIP ntrip_ros2/1.0\r\n"
                    f"Authorization: Basic {auth}\r\n"
                    f"Accept: */*\r\n\r\n").encode()

    def _connect_once(self):
        self.get_logger().info(
            f"Connecting to {self.caster}:{self.port}/{self.mount} ({'HTTP/1.0' if self.http10 else 'HTTP/1.1'})"
        )
        s = socket.create_connection((self.caster, self.port), timeout=10)
        # TCP keepalive против idle-разрывов (Linux)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            if hasattr(socket, "TCP_KEEPIDLE"):
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 60)   # сек до 1-й пробы
            if hasattr(socket, "TCP_KEEPINTVL"):
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 10)  # интервал проб
            if hasattr(socket, "TCP_KEEPCNT"):
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 5)     # число проб
        except Exception as e:
            self.get_logger().warn(f"TCP keepalive setup failed: {e}")


        s.settimeout(10)
        s.sendall(self._http_req())

        # читаем только первую строку статуса
        line = b""
        while b"\n" not in line and len(line) < 256:
            b1 = s.recv(1)
            if not b1:
                break
            line += b1

        status = line.decode(errors='ignore').strip()
        self.get_logger().info(f"NTRIP status line: {status if status else '<empty>'}")
        ok = ("200 OK" in status) or status.startswith("ICY 200 OK")
        if not ok:
            s.close()
            raise RuntimeError(f"NTRIP bad response: {status}")

        self.get_logger().info("NTRIP stream: 200 OK")
        s.settimeout(None)   # дальше поток без таймаута
        self._sock = s

    def _run_loop(self):
        while not self._stop.is_set():
            try:
                self._connect_once()
                while not self._stop.is_set():
                    data = self._sock.recv(self.chunk)
                    if not data:
                        raise ConnectionError("stream closed")
                    self._bytes_total += len(data)

                    msg = RtcmMessage()
                    # rtcm_msgs/Message: uint8[] message
                    msg.message = list(data)
                    self.pub.publish(msg)

            except Exception as e:
                self.get_logger().warn(f"NTRIP error: {e}; reconnect in {self.reconnect_delay}s")
                try:
                    if self._sock:
                        self._sock.close()
                except Exception:
                    pass
                self._sock = None
                time.sleep(self.reconnect_delay)

    def _send_gga_tick(self):
        if not self._sock or self.gga_lat is None or self.gga_lon is None:
            return
        gga = nmea_gga_from_fixed(self.gga_lat, self.gga_lon, self.gga_alt)
        if gga:
            try:
                self._sock.sendall(gga.encode())
                self.get_logger().debug("GGA sent")
            except Exception as e:
                self.get_logger().warn(f"GGA send failed: {e}")

    def stop(self):
        self._stop.set()
        try:
            if self._sock:
                self._sock.close()
        except Exception:
            pass
        self._sock = None
        if self._th.is_alive():
            self._th.join(timeout=1.0)

    def destroy_node(self):
        self.stop()
        super().destroy_node()

def main():
    ap = argparse.ArgumentParser(description="ROS2 NTRIP → /ntrip_client/rtcm publisher")
    ap.add_argument("--caster", required=True)
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--mount", required=True)
    ap.add_argument("--user", required=True)
    # ВАЖНО: nargs='?' и const='' — чтобы допустим был флаг без значения
    ap.add_argument("--password", nargs='?', const='', default=None,
                    help="If omitted/empty, NTRIP_PASSWORD env var will be used")

    ap.add_argument("--topic", default="/ntrip_client/rtcm")
    ap.add_argument("--chunk", type=int, default=4096)
    ap.add_argument("--reconnect", type=int, default=5)
    ap.add_argument("--send-gga", action="store_true")
    ap.add_argument("--gga-period", type=float, default=10.0)
    ap.add_argument("--gga-lat", type=float, default=None)
    ap.add_argument("--gga-lon", type=float, default=None)
    ap.add_argument("--gga-alt", type=float, default=None)
    ap.add_argument("--best-effort", action="store_true")
    ap.add_argument("--qos-depth", type=int, default=10)
    ap.add_argument("--http10", action="store_true")

    # <<< главное отличие: парсим БЕЗ ros-аргументов >>>
    cli = sys.argv[1:]
    clean_cli = remove_ros_args(cli)
    args = ap.parse_args(clean_cli)

    # фоллбэк пароля
    if not args.password:  # None или пустая строка
        env_pwd = os.getenv('NTRIP_PASSWORD')
        if env_pwd:
            args.password = env_pwd
        else:
            ap.error("Provide --password or set NTRIP_PASSWORD env var")

    rclpy.init()  # пусть rclpy прочитает свои ROS-аргументы из sys.argv
    node = NtripToTopic(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()