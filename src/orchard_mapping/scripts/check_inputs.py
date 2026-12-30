#!/usr/bin/env python3
"""Ten-second input/TF smoke check; this does not certify SLAM accuracy."""
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

class Check(Node):
    def __init__(self):
        super().__init__('orchard_check_inputs')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/wheel/odom')
        self.declare_parameter('imu_topic', '/camera/camera/imu')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('use_imu', True)
        self.messages = {}
        self.counts = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.subs = []
        types = [('scan', LaserScan), ('odom', Odometry)]
        if self.get_parameter('use_imu').value:
            types.append(('imu', Imu))
        for key, msgtype in types:
            topic = self.get_parameter(key + '_topic').value
            self.subs.append(self.create_subscription(
                msgtype, topic, lambda msg, key=key: self.receive(key, msg),
                qos_profile_sensor_data))
    def receive(self, key, msg):
        self.messages[key] = msg
        self.counts[key] = self.counts.get(key, 0) + 1
    def report(self):
        ok = True
        base = self.get_parameter('base_frame').value
        for key in self.counts:
            msg = self.messages[key]
            print(f'{key}: {self.counts[key]} messages, frame={msg.header.frame_id}')
        required = ['scan', 'odom'] + (['imu'] if self.get_parameter('use_imu').value else [])
        for key in required:
            if key not in self.messages:
                print(f'FAIL: no {key} messages'); ok = False; continue
            msg = self.messages[key]
            age = (self.get_clock().now().nanoseconds -
                   Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
            if age < -0.1 or age > 1.0:
                print(f'FAIL: {key} timestamp age={age:.2f}s'); ok = False
            if key in ('scan', 'imu'):
                try:
                    self.buffer.lookup_transform(base, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp))
                except Exception as exc:
                    print(f'FAIL: {base} <- {msg.header.frame_id} at stamp: {exc}'); ok = False
        scan = self.messages.get('scan')
        if scan and not any(math.isfinite(x) and scan.range_min <= x <= scan.range_max
                            for x in scan.ranges):
            print('FAIL: scan has no valid range'); ok = False
        try:
            self.buffer.lookup_transform(self.get_parameter('odom_frame').value, base, Time())
        except Exception as exc:
            print(f'FAIL: odom TF missing: {exc}'); ok = False
        print('PASS: input smoke check only' if ok else 'FAIL: fix inputs/TF before mapping')
        return ok

def main():
    rclpy.init()
    node = Check()
    deadline = time.monotonic() + 10
    try:
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        passed = node.report()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if passed else 1)

if __name__ == '__main__':
    main()
