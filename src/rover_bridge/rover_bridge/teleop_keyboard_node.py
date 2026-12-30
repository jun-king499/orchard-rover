#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray

HELP = """
W/↑ 전진 | S/↓ 후진 (조향 유지)
A/← 좌측으로 한 단계 | D/→ 우측으로 한 단계 (정지 중 주행 시작 안 함)
Space 주행 정지 + 조향 목표 0°
Q/E 좌/우 제자리 회전 (기존 8 RPM)
R 활성화 | F 정지/비활성화
+/- 선속도 조절 | ]/[ 조향 단계 조절 | H 도움말
키에서 손을 떼어도 주행 유지. Space로 정지.
조향 표시는 안쪽 앞바퀴 목표각; 실제 측정각이 아님.
"""

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('rover_keyboard_teleop')
        for name, value in [('linear_speed', 0.12), ('linear_step', 0.01),
                            ('steer_step_deg', 2.0), ('steer_limit_deg', 47.73),
                            ('publish_hz', 20.0)]:
            self.declare_parameter(name, value)
            setattr(self, name, float(self.get_parameter(name).value))
        import math
        if not all(math.isfinite(x) and x > 0 for x in
                   [self.linear_speed, self.linear_step, self.steer_step_deg,
                    self.steer_limit_deg, self.publish_hz]):
            raise ValueError('Teleop parameters must be positive finite numbers')
        self.linear_speed = min(0.5, self.linear_speed)
        self.enabled = False
        self.direction = 0
        self.angle = 0.0
        self.pivot = 0.0
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/rover/teleop_command', 1)
        self.enable_pub = self.create_publisher(Bool, '/rover_enable', 10)
        self.create_timer(1 / self.publish_hz, self.publish_cmd)
        print(HELP, flush=True)
        self.print_status()

    def print_status(self):
        print(f'\r[speed {self.linear_speed:.2f} m/s] [steer {self.angle:+.2f}°] '
              f'[step {self.steer_step_deg:.1f}°] [enabled {self.enabled}]', flush=True)

    def publish_enable(self, enabled):
        self.stop()
        self.enabled = enabled
        self.enable_pub.publish(Bool(data=enabled))

    def stop(self):
        self.direction = 0
        self.angle = 0.0
        self.pivot = 0.0
        for _ in range(3):
            self.publish_cmd()

    def publish_cmd(self):
        data = [self.direction * self.linear_speed, self.angle, self.pivot]
        if not self.enabled:
            data = [0.0, 0.0, 0.0]
        self.cmd_pub.publish(Float64MultiArray(data=data))

    def handle_key(self, key):
        k = key.lower()
        if key == ' ':
            self.stop()
        elif k == 'r':
            self.publish_enable(True)
        elif k == 'f':
            self.publish_enable(False)
        elif key in ('+', '='):
            self.linear_speed = min(0.5, self.linear_speed + self.linear_step)
        elif key in ('-', '_'):
            self.linear_speed = max(0.02, self.linear_speed - self.linear_step)
        elif key == ']':
            self.steer_step_deg = min(10.0, self.steer_step_deg + 1)
        elif key == '[':
            self.steer_step_deg = max(0.5, self.steer_step_deg - 1)
        elif k == 'h':
            print(HELP, flush=True)
        elif not self.enabled:
            print('먼저 R로 활성화하세요.', flush=True)
        elif k in ('w', 's') or key in ('\x1b[A', '\x1b[B'):
            self.direction = 1 if k == 'w' or key == '\x1b[A' else -1
            self.pivot = 0.0
        elif k in ('a', 'd') or key in ('\x1b[D', '\x1b[C'):
            if self.pivot:
                self.direction = 0
                self.pivot = 0.0
            delta = self.steer_step_deg if k == 'a' or key == '\x1b[D' else -self.steer_step_deg
            self.angle = max(-self.steer_limit_deg, min(self.steer_limit_deg, self.angle + delta))
        elif k in ('q', 'e'):
            self.direction = 0
            self.angle = 0.0
            self.pivot = 1.0 if k == 'q' else -1.0
        self.publish_cmd()
        self.print_status()


def read_key(fd):
    # 일반 키 1바이트 또는 방향키 escape sequence를 읽음
    ch = sys.stdin.read(1)
    if ch != '\x1b':
        return ch

    seq = ch
    if select.select([sys.stdin], [], [], 0.03)[0]:
        seq += sys.stdin.read(1)
    if select.select([sys.stdin], [], [], 0.03)[0]:
        seq += sys.stdin.read(1)
    return seq


def main(args=None):
    if not sys.stdin.isatty():
        print('ERROR: teleop_keyboard는 실제 터미널(TTY)에서 실행해야 합니다.')
        return

    rclpy.init(args=args)
    node = KeyboardTeleop()

    old_settings = termios.tcgetattr(sys.stdin.fileno())
    try:
        tty.setraw(sys.stdin.fileno())

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if select.select([sys.stdin], [], [], 0.03)[0]:
                key = read_key(sys.stdin.fileno())
                if key == '\x03':  # Ctrl-C
                    break
                node.handle_key(key)

    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.02)
            node.publish_enable(False)
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_settings)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            print('\nRover stopped and disabled.', flush=True)


if __name__ == '__main__':
    main()
