#!/usr/bin/env python3
"""
rover_bridge / serial_bridge_node (Ackermann 4WS version)
==================================================
Jetson Orin Nano (ROS2 Humble) <-> Arduino Mega 2560 시리얼 브리지

구조:
  [/cmd_vel (geometry_msgs/Twist)] --구독--> 이 노드
        이 노드가 주행6/조향4 목표값을 계산
  --(시리얼, 아두이노 프로토콜 V/S/E/P)--> [Arduino Mega: PID 실행]
  [Arduino Mega: 텔레메트리 T ...] --(시리얼)--> 이 노드
        --발행--> [/joint_states (sensor_msgs/JointState)]

주요 변경점:
  - 일반 주행 회전 모드에서 4WS Ackermann 조향각 계산 적용
  - 일반 주행 회전 모드에서 6개 바퀴의 궤적 반경에 따라 개별 RPM 계산 적용
  - 제자리 회전은 기존 P L / P R 프리셋 유지

주행모터 순서(0~5): FL FR ML MR RL RR
조향모터 순서(0~3): FL FR RL RR
==================================================
"""

import math
import threading
import time

import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray


# ============================================================
#  로버 기본 사양
# ============================================================
WHEEL_DIAMETER_M = 0.260
WHEEL_RADIUS_M = WHEEL_DIAMETER_M / 2.0
MAX_RPM = 20.0
STEER_LIMIT_DEG = 47.73

# 인덱스
IDX_FL = 0
IDX_FR = 1
IDX_ML = 2
IDX_MR = 3
IDX_RL = 4
IDX_RR = 5
NUM_DRIVE = 6
NUM_STEER = 4

DRIVE_LEFT_IDX = (IDX_FL, IDX_ML, IDX_RL)
DRIVE_RIGHT_IDX = (IDX_FR, IDX_MR, IDX_RR)

# 모드 전환 기준
PIVOT_LINEAR_THRESHOLD = 0.02   # m/s
PIVOT_RPM = 8.0                 # pivot 시 고정 rpm
TURN_EPS = 1e-4                 # rad/s 보다 작으면 직진 처리
CMD_RESEND_HZ = 20.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def sign(x):
    if x > 0:
        return 1.0
    if x < 0:
        return -1.0
    return 0.0


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('rover_serial_bridge')

        # ---------------- 파라미터 ----------------
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_track_m', 1.0)   # 좌우 바퀴 간 거리 T
        self.declare_parameter('wheel_base_m', 1.1)    # 전후 조향축 간 거리 L
        self.declare_parameter('max_rpm', MAX_RPM)
        self.declare_parameter('steer_limit_deg', STEER_LIMIT_DEG)

        port = self.get_parameter('serial_port').get_parameter_value().string_value
        baud = self.get_parameter('baud_rate').get_parameter_value().integer_value
        self.wheel_track = self.get_parameter('wheel_track_m').get_parameter_value().double_value
        self.wheel_base = self.get_parameter('wheel_base_m').get_parameter_value().double_value
        self.max_rpm = self.get_parameter('max_rpm').get_parameter_value().double_value
        self.steer_limit_deg = self.get_parameter('steer_limit_deg').get_parameter_value().double_value

        # 현재 설정으로 가능한 최소 일반 회전 반경
        self.min_turn_radius = (self.wheel_track / 2.0) + \
            (self.wheel_base / 2.0) / math.tan(math.radians(self.steer_limit_deg))

        self.declare_parameter('incremental_teleop', False)
        self.incremental_teleop = bool(self.get_parameter('incremental_teleop').value)
        self._last_manual = 0.0

        # ---------------- 시리얼 연결 ----------------
        self.get_logger().info(f'아두이노 연결 시도: {port} @ {baud}')
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(2.0)
        self.ser.reset_input_buffer()

        # ---------------- 상태 ----------------
        self.enabled = False
        self.target_rpm = [0.0] * NUM_DRIVE
        self.target_deg = [0.0] * NUM_STEER
        self._mode = 'drive'
        self._pivot_dir = 'L'
        self._lock = threading.Lock()

        # ---------------- ROS2 인터페이스 ----------------
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.manual_sub = self.create_subscription(
            Float64MultiArray, '/rover/teleop_command', self.on_manual, 1)
        self.enable_sub = self.create_subscription(
            Bool, '/rover_enable', self.on_enable, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.joint_names = [
            'wheel_FL', 'wheel_FR', 'wheel_ML', 'wheel_MR', 'wheel_RL', 'wheel_RR',
            'steer_FL', 'steer_FR', 'steer_RL', 'steer_RR',
        ]

        # 주기적으로 마지막 명령 재전송
        self.create_timer(1.0 / CMD_RESEND_HZ, self.on_resend_timer)

        # 시리얼 읽기 스레드
        self._stop = False
        self._rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self._rx_thread.start()

        self.get_logger().info(
            'rover_serial_bridge 준비 완료. '
            '/rover_enable 에 true 를 보내면 활성화됩니다. '
            f'(Ackermann 4WS enabled, L={self.wheel_base:.3f} m, T={self.wheel_track:.3f} m)'
        )

    # ============================================================
    #  /cmd_vel -> 주행/조향 목표값 계산
    # ============================================================
    def on_cmd_vel(self, msg: Twist):
        if self.incremental_teleop:
            return
        v = msg.linear.x
        w = msg.angular.z

        with self._lock:
            # ---- 제자리 회전 모드 ----
            if abs(v) < PIVOT_LINEAR_THRESHOLD and abs(w) > TURN_EPS:
                spin_left = 1.0 if w > 0 else -1.0
                self._pivot_dir = 'L' if w > 0 else 'R'
                self._mode = 'pivot'
                rpm = PIVOT_RPM
                for i in DRIVE_LEFT_IDX:
                    self.target_rpm[i] = -spin_left * rpm
                for i in DRIVE_RIGHT_IDX:
                    self.target_rpm[i] = spin_left * rpm
                self.target_deg = [0.0] * NUM_STEER
                return

            # ---- 일반 주행/회전 모드 ----
            self._mode = 'drive'
            rpm_vals, steer_vals = self.compute_ackermann_4ws(v, w)
            self.target_rpm = rpm_vals
            self.target_deg = steer_vals

    def on_manual(self, msg):
        # Atomic command: speed m/s, INNER front wheel angle degrees, pivot -1/0/+1.
        if not self.incremental_teleop:
            return
        values = list(msg.data)
        if len(values) != 3 or not all(math.isfinite(x) for x in values):
            return  # invalid packets do not refresh timeout
        v, angle, pivot = values
        if abs(v) > 0.5 or pivot not in (-1.0, 0.0, 1.0):
            return
        with self._lock:
            self._last_manual = time.monotonic()
            if not self.enabled:
                self.target_rpm = [0.0] * 6
                self.target_deg = [0.0] * 4
                self._mode = 'drive'
                return
            if pivot:
                self._mode = 'pivot'
                self._pivot_dir = 'L' if pivot > 0 else 'R'
                self.target_rpm = [-pivot * PIVOT_RPM, pivot * PIVOT_RPM] * 3
                self.target_deg = [0.0] * 4
                return
            self._mode = 'drive'
            angle = clamp(angle, -self.steer_limit_deg, self.steer_limit_deg)
            if abs(angle) < 1e-6:
                self.target_rpm, self.target_deg = self.compute_ackermann_4ws(v, 0.0)
                return
            radius = self.wheel_track / 2 + self.wheel_base / 2 / math.tan(math.radians(abs(angle)))
            # Positive synthetic speed gives geometry independent of forward/reverse.
            rpm, deg = self.compute_ackermann_4ws(0.12, sign(angle) * 0.12 / radius)
            scaled = [r * v / 0.12 for r in rpm]
            peak = max(abs(r) for r in scaled)
            scale = min(1.0, self.max_rpm / peak) if peak else 1.0
            self.target_rpm = [r * scale for r in scaled]
            self.target_deg = deg

    def compute_ackermann_4ws(self, v: float, w: float):
        """
        4WS Ackermann 계산.
        - 입력: 차체 중심 기준 선속도 v [m/s], 각속도 w [rad/s]
        - 출력:
            rpm_vals  : [FL, FR, ML, MR, RL, RR]
            steer_deg : [FL, FR, RL, RR]

        가정:
        - 전륜/후륜은 역상 조향(counter-phase steering)
        - 중간 바퀴 ML/MR 은 조향하지 않음
        - 일반 주행 회전에서 각 바퀴 속도는 ICR까지의 반경에 비례
        """
        # 직진 또는 거의 직진
        if abs(w) < TURN_EPS or abs(v) < 1e-6:
            rpm = clamp((v / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0,
                        -self.max_rpm, self.max_rpm)
            return [rpm] * NUM_DRIVE, [0.0, 0.0, 0.0, 0.0]

        turn_left = (w > 0.0)
        speed_sign = sign(v)

        # 중심 회전반경 (항상 양수로 사용)
        R = abs(v / w)

        # 조향 한계를 넘지 않도록 최소 반경 보정
        if R < self.min_turn_radius:
            R = self.min_turn_radius

        L2 = self.wheel_base / 2.0
        T2 = self.wheel_track / 2.0

        # 안쪽/바깥쪽 조향각 크기
        inner_deg = math.degrees(math.atan2(L2, max(R - T2, 1e-6)))
        outer_deg = math.degrees(math.atan2(L2, R + T2))
        inner_deg = clamp(inner_deg, -self.steer_limit_deg, self.steer_limit_deg)
        outer_deg = clamp(outer_deg, -self.steer_limit_deg, self.steer_limit_deg)

        if turn_left:
            steer_deg = [inner_deg, outer_deg, -inner_deg, -outer_deg]  # FL FR RL RR
        else:
            steer_deg = [-outer_deg, -inner_deg, outer_deg, inner_deg]  # FL FR RL RR

        # 차체 중심 속도 -> 차체 yaw rate (보정된 R 사용)
        omega_body = abs(v) / R

        # 각 바퀴가 ICR로부터 떨어진 반경
        r_inner_mid = max(R - T2, 1e-6)
        r_outer_mid = R + T2
        r_inner_corner = math.hypot(L2, r_inner_mid)
        r_outer_corner = math.hypot(L2, r_outer_mid)

        if turn_left:
            v_fl = speed_sign * omega_body * r_inner_corner
            v_fr = speed_sign * omega_body * r_outer_corner
            v_ml = speed_sign * omega_body * r_inner_mid
            v_mr = speed_sign * omega_body * r_outer_mid
            v_rl = speed_sign * omega_body * r_inner_corner
            v_rr = speed_sign * omega_body * r_outer_corner
        else:
            v_fl = speed_sign * omega_body * r_outer_corner
            v_fr = speed_sign * omega_body * r_inner_corner
            v_ml = speed_sign * omega_body * r_outer_mid
            v_mr = speed_sign * omega_body * r_inner_mid
            v_rl = speed_sign * omega_body * r_outer_corner
            v_rr = speed_sign * omega_body * r_inner_corner

        rpm_vals = [
            clamp((v_fl / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
            clamp((v_fr / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
            clamp((v_ml / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
            clamp((v_mr / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
            clamp((v_rl / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
            clamp((v_rr / (2.0 * math.pi * WHEEL_RADIUS_M)) * 60.0, -self.max_rpm, self.max_rpm),
        ]

        return rpm_vals, steer_deg

    def on_enable(self, msg: Bool):
        with self._lock:
            self.enabled = bool(msg.data)
            if self.incremental_teleop:
                self.target_rpm = [0.0] * 6
                self.target_deg = [0.0] * 4
                self._mode = 'drive'
                self._last_manual = 0.0
        self.send_line(f'E {1 if self.enabled else 0}')
        self.get_logger().info(f'시스템 {"활성화" if self.enabled else "비활성화"} 명령 전송')

    # ============================================================
    #  주기 재전송
    # ============================================================
    def on_resend_timer(self):
        if not self.enabled:
            return
        with self._lock:
            if self.incremental_teleop and time.monotonic() - self._last_manual > 0.5:
                self.target_rpm = [0.0] * 6
                self.target_deg = [0.0] * 4
                self._mode = 'drive'
            mode = self._mode
            if mode == 'pivot':
                self.send_line(f'P {self._pivot_dir}')
            rpm_str = ' '.join(f'{r:.2f}' for r in self.target_rpm)
            deg_str = ' '.join(f'{d:.2f}' for d in self.target_deg)
        self.send_line(f'V {rpm_str}')
        if mode != 'pivot':
            self.send_line(f'S {deg_str}')

    def send_line(self, s: str):
        try:
            self.ser.write((s + '\n').encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().error(f'시리얼 전송 실패: {e}')

    # ============================================================
    #  아두이노 텔레메트리 수신
    # ============================================================
    def rx_loop(self):
        buf = b''
        while not self._stop:
            try:
                chunk = self.ser.read(256)
            except serial.SerialException:
                time.sleep(0.5)
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                self.handle_line(line.decode('ascii', errors='ignore').strip())

    def handle_line(self, line: str):
        if not line:
            return
        if line.startswith('#'):
            self.get_logger().info(f'[Arduino] {line}')
            return
        if not line.startswith('T '):
            return

        tok = line.split()
        try:
            idx_v = tok.index('V')
            idx_s = tok.index('S')
            idx_e = tok.index('E')
            rpm_vals = [float(x) for x in tok[idx_v + 1:idx_s]]
            deg_vals = [float(x) for x in tok[idx_s + 1:idx_e]]
            if len(rpm_vals) != NUM_DRIVE or len(deg_vals) != NUM_STEER:
                return
        except (ValueError, IndexError):
            return

        self.publish_joint_states(rpm_vals, deg_vals)

    def publish_joint_states(self, rpm_vals, deg_vals):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        wheel_vel_rads = [r * 2 * math.pi / 60.0 for r in rpm_vals]
        steer_pos_rad = [math.radians(d) for d in deg_vals]
        msg.velocity = wheel_vel_rads + [0.0] * NUM_STEER
        msg.position = [0.0] * NUM_DRIVE + steer_pos_rad
        self.joint_pub.publish(msg)

    def destroy_node(self):
        self._stop = True
        try:
            self.send_line('E 0')
            time.sleep(0.05)
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
