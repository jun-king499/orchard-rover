#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

class FrontScan(Node):

    def __init__(self):
        super().__init__('front_scan_filter')

        self.pub = self.create_publisher(
            LaserScan,
            '/scan_front',
            qos_profile_sensor_data
        )

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.callback,
            qos_profile_sensor_data
        )

        self.first = True

        self.get_logger().info(
            'Front LiDAR filter: -180 to 0 degrees'
        )

    def callback(self, msg):

        if not msg.ranges or msg.angle_increment <= 0:
            return

        indices = [
            i for i in range(len(msg.ranges))
            if -math.pi - 1e-6 <=
            msg.angle_min + i * msg.angle_increment
            <= 1e-6
        ]

        if not indices:
            return

        start = indices[0]
        end = indices[-1] + 1

        out = LaserScan()

        out.header = msg.header

        out.angle_min = (
            msg.angle_min + start * msg.angle_increment
        )

        out.angle_max = (
            msg.angle_min + (end - 1) * msg.angle_increment
        )

        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        out.ranges = msg.ranges[start:end]

        if len(msg.intensities) == len(msg.ranges):
            out.intensities = msg.intensities[start:end]

        stamp_ns = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
            + round(start * msg.time_increment * 1e9)
        )

        out.header.stamp.sec = stamp_ns // 1000000000
        out.header.stamp.nanosec = stamp_ns % 1000000000

        self.pub.publish(out)

        if self.first:
            self.get_logger().info(
                f'Original: {len(msg.ranges)} points, '
                f'Front: {len(out.ranges)} points'
            )
            self.first = False

def main():
    rclpy.init()
    node = FrontScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
