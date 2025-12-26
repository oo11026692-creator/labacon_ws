#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import serial
import time
import struct
import json
import traceback

class Erp42DriverNode(Node):
    def __init__(self):
        super().__init__('erp42_driver_node')
        self.get_logger().info('Initializing Erp42DriverNode...')

        # ===== Parameters =====
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('max_speed_kmh', 25.0)   # 최후 안전선(컨트롤러 과속 보호)
        self.declare_parameter('heartbeat_hz', 20.0)    # 송신 주기
        self.declare_parameter('cmd_timeout', 0.5)      # 이 시간 동안 명령 없으면 0,0 송신

        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.max_speed_mps = float(self.get_parameter('max_speed_kmh').value) / 3.6
        hz = float(self.get_parameter('heartbeat_hz').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        # ===== State =====
        self.target_linear_velocity = 0.0   # [m/s] (+: FWD, -: REV)
        self.target_angular_velocity = 0.0  # [rad/s] (드라이버에서 조향으로 변환)
        self.seq_num = 0
        self._last_cmd_time = time.monotonic()

        # ===== Serial Open (retry) =====
        self.ser = None
        while rclpy.ok() and self.ser is None:
            try:
                self.get_logger().info(f'Attempting to open serial port {self.port}...')
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
                self.get_logger().info(f'Connected to {self.port}@{self.baudrate}')
            except serial.SerialException as e:
                self.get_logger().warning(f'Port open failed: {e}, retry in 5s')
                time.sleep(5)
            except Exception as e:
                # Prevent unexpected exceptions from terminating the node without logs.
                self.get_logger().error(f'Unexpected error while opening {self.port}: {e}')
                self.get_logger().debug(f'Exception detail:\n{traceback.format_exc()}')
                time.sleep(5)
        if not rclpy.ok() or self.ser is None:
            return

        # ===== ROS I/O =====
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.response_pub = self.create_publisher(String, '/erp42_response', 10)
        self.status_pub   = self.create_publisher(String, '/erp42_status',   10)

        # 주기 송신 타이머 (기본 20 Hz)
        period = 1.0 / max(20.0, hz)
        self.create_timer(period, self.send_command_callback)

        self.get_logger().info(
            f"ERP-42 Driver Node started (heartbeat={1.0/period:.1f} Hz, "
            f"max_speed={self.max_speed_mps*3.6:.1f} km/h, timeout={self.cmd_timeout}s)"
        )

    # ========================
    # /cmd_vel subscriber
    # ========================
    def cmd_vel_callback(self, msg: Twist):
        self.target_linear_velocity = float(msg.linear.x)
        self.target_angular_velocity = float(msg.angular.z)
        self._last_cmd_time = time.monotonic()

    # ========================
    # Status packet parser
    # ========================
    def parse_status_packet(self, data: bytes):
        if len(data) < 18:
            return None
        b = list(data[:18])

        mode = 'Manual' if b[3] == 0x00 else 'Auto'
        estop = bool(b[4])
        gear_map = {0: 'Forward', 1: 'Neutral', 2: 'Reverse'}
        gear = gear_map.get(b[5], b[5])
        speed_raw = struct.unpack('<H', bytes([b[6], b[7]]))[0]   # km/h * 10
        speed = speed_raw / 10.0
        raw_steer = struct.unpack('<h', bytes([b[8], b[9]]))[0]
        steer = raw_steer / 71.0
        brake = b[10]
        encoder = struct.unpack('<i', bytes(b[11:15]))[0]
        alive = b[15]

        return {
            'mode': mode, 'e_stop': estop, 'gear': gear,
            'speed_kph': speed, 'steer_deg': steer,
            'brake': brake, 'encoder': encoder, 'alive': alive
        }

    # ========================
    # Periodic TX (heartbeat)
    # ========================
    def send_command_callback(self):
        if not self.ser or not self.ser.is_open:
            return

        now = time.monotonic()

        # --- Timeout: 최근 명령 없으면 안전 정지 ---
        timed_out = (now - self._last_cmd_time) > self.cmd_timeout
        v_cmd = 0.0 if timed_out else self.target_linear_velocity
        w_cmd = 0.0 if timed_out else self.target_angular_velocity

        # --- Gear & speed (최후 안전선으로 최고속도 제한만 적용) ---
        if v_cmd >= 0.0:
            gear = 0x00   # Forward
            v_abs = v_cmd
        else:
            gear = 0x02   # Reverse
            v_abs = -v_cmd

        # clamp to max_speed_mps
        if self.max_speed_mps > 0.0:
            v_abs = max(0.0, min(v_abs, self.max_speed_mps))
        else:
            v_abs = 0.0

        # ERP42 속도 포맷: (km/h * 10) 2바이트
        kph10 = int(round(v_abs * 3.6 * 10))
        speed_hi = (kph10 >> 8) & 0xFF
        speed_lo = kph10 & 0xFF

        # --- Steering 변환 (기존 스케일과 동일 유지) ---
        # 주의: 원본 코드에서 -angular/0.49*2000 스케일 사용 → 그대로 유지
        steer_cmd = int(max(-2000, min(-w_cmd / 0.49 * 2000, 2000)))
        steer_val = (steer_cmd + (1 << 16)) & 0xFFFF
        steer0, steer1 = (steer_val >> 8) & 0xFF, steer_val & 0xFF

        # --- Brake: 기존 유지 (필요시 파라미터화 가능) ---
        brake = 0x01

        # --- Packet 구성 (원본 형식 유지) ---
        packet = [
            0x53, 0x54, 0x58,  # 'S','T','X'
            0x01,              # Auto
            0x00,              # e-stop off
            gear,
            speed_hi, speed_lo,
            steer0, steer1,
            brake,
            self.seq_num,
            0x0D, 0x0A
        ]
        self.seq_num = (self.seq_num + 1) & 0xFF

        # --- 송수신 ---
        try:
            self.ser.write(bytes(packet))
            raw = self.ser.read(18)
            if raw:
                self.response_pub.publish(String(data=str(raw)))
                status = self.parse_status_packet(raw)
                if status is not None:
                    self.status_pub.publish(String(data=json.dumps(status)))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}')
        except Exception as e:
            self.get_logger().error(f'Unexpected serial I/O error: {e}')
            self.get_logger().debug(f'Exception detail:\n{traceback.format_exc()}')

    # ========================
    # Graceful shutdown
    # ========================
    def destroy_node(self):
        if self.ser and self.ser.is_open:
            # 안전 정지 패킷 전송 후 포트 닫기
            stop = bytes([0x53,0x54,0x58, 0x01,0x00, 0x00,0x00,0x00, 0x00,0x00, 0x01, 0x00, 0x0D,0x0A])
            try:
                self.ser.write(stop)
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Erp42DriverNode()
    if node.ser:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
