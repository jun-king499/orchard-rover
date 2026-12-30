#!/usr/bin/env python3
"""Measured middle-wheel velocities to body twist; no TF is published."""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry

class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        defaults = {'wheel_radius_m': 0.13, 'wheel_track_m': 1.0,
                    'left_sign': 1.0, 'right_sign': 1.0,
                    'max_gap_s': 0.5, 'velocity_variance': 0.01,
                    'yaw_rate_variance': 0.04}
        for k,v in defaults.items():
            self.declare_parameter(k,v)
        self.values = {k: self.get_parameter(k).value for k in defaults}
        if self.values['wheel_radius_m'] <= 0 or self.values['wheel_track_m'] <= 0:
            raise ValueError('wheel radius and track must be positive')
        self.pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self.receive, 10)
        self.last = None
        self.x = self.y = self.yaw = 0.0

    def receive(self, msg):
        try:
            vl = msg.velocity[msg.name.index('wheel_ML')] * self.values['wheel_radius_m'] * self.values['left_sign']
            vr = msg.velocity[msg.name.index('wheel_MR')] * self.values['wheel_radius_m'] * self.values['right_sign']
        except (ValueError, IndexError):
            return
        if not all(math.isfinite(v) for v in (vl,vr)):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and t <= self.last:
            self.last = t
            return
        v = (vl + vr) / 2.0
        w = (vr - vl) / self.values['wheel_track_m']
        if self.last is not None:
            dt = t - self.last
            if dt <= self.values['max_gap_s']:
                heading = self.yaw + w * dt / 2.0
                self.x += v * math.cos(heading) * dt
                self.y += v * math.sin(heading) * dt
                self.yaw += w * dt
        self.last = t
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.orientation.z = math.sin(self.yaw/2)
        out.pose.pose.orientation.w = math.cos(self.yaw/2)
        for i in (0,7,14,21,28,35):
            out.pose.covariance[i] = 1e6  # pose is not fused
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        out.twist.covariance[0] = self.values['velocity_variance']
        out.twist.covariance[7] = 0.04
        out.twist.covariance[35] = self.values['yaw_rate_variance']
        for i in (14,21,28):
            out.twist.covariance[i] = 1e6
        self.pub.publish(out)

def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
