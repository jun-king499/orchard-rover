import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from .core import Integrator

class WheelOdometry(Node):
    def __init__(self):
        super().__init__('rover_wheel_odom')
        defaults = {'wheel_radius_m': 0.13, 'wheel_track_m': 1.0,
                    'left_joint': 'wheel_MR', 'right_joint': 'wheel_ML',
                    'input_topic': '/joint_states', 'output_topic': '/wheel/odom',
                    'odom_frame': 'wheel_odom', 'base_frame': 'base_link',
                    'max_gap_sec': 0.5, 'input_timeout_sec': 1.0,
                    'linear_variance': 0.01, 'yaw_rate_variance': 0.04}
        self.p = {k: self.declare_parameter(k,v).value for k,v in defaults.items()}
        for k in ('input_timeout_sec', 'linear_variance', 'yaw_rate_variance'):
            if not math.isfinite(self.p[k]) or self.p[k] <= 0:
                raise ValueError(k + ' must be finite and positive')
        if self.p['left_joint'] == self.p['right_joint']:
            raise ValueError('Left and right joints must be distinct')
        self.core = Integrator(self.p['wheel_radius_m'], self.p['wheel_track_m'], self.p['max_gap_sec'])
        self.pub = self.create_publisher(Odometry, self.p['output_topic'], 10)
        self.sub = self.create_subscription(JointState, self.p['input_topic'], self.receive, qos_profile_sensor_data)
        self.last_valid = time.monotonic()
        self.warned = False
        self.last_warning = -math.inf
        self.create_timer(0.25, self.check_stale)
        self.get_logger().info('Read-only /wheel/odom; NO TF, NO motor commands. Pose is planar diagnostic only.')

    def warn(self, text):
        now = time.monotonic()
        if now - self.last_warning > 2.0:
            self.get_logger().warning(text)
            self.last_warning = now

    def check_stale(self):
        if time.monotonic() - self.last_valid > self.p['input_timeout_sec']:
            self.core.break_continuity()
            if not self.warned:
                self.get_logger().warning('No valid joint feedback: odometry publication stopped; not publishing fake zero speed.')
                self.warned = True

    def receive(self, msg):
        try:
            if len(set(msg.name)) != len(msg.name):
                raise ValueError('Duplicate joint names')
            i = msg.name.index(self.p['left_joint'])
            j = msg.name.index(self.p['right_joint'])
            left, right = -msg.velocity[i], -msg.velocity[j]
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - t
            if age > self.p['input_timeout_sec'] or age < -0.1:
                raise ValueError('Stale/future source timestamp; check ROS clocks')
            if time.monotonic() - self.last_valid > self.p['input_timeout_sec']:
                self.core.break_continuity()
            v, w, status = self.core.update(t, left, right)
        except (ValueError, IndexError) as exc:
            self.core.break_continuity()
            self.warn(str(exc))
            return
        self.last_valid = time.monotonic()
        self.warned = False
        if status == 'gap':
            self.warn('Input gap: missing interval not integrated; pose distance is incomplete.')
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.p['odom_frame']
        out.child_frame_id = self.p['base_frame']
        out.pose.pose.position.x = self.core.x
        out.pose.pose.position.y = self.core.y
        out.pose.pose.orientation.z = math.sin(self.core.yaw/2)
        out.pose.pose.orientation.w = math.cos(self.core.yaw/2)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        # Pose is for diagnostic display, not a calibrated fusion measurement.
        for i in range(6):
            out.pose.covariance[i*7] = 1e6
            out.twist.covariance[i*7] = 1e6
        # Provisional variances, to be calibrated; never treat other zeros as observations.
        out.twist.covariance[0] = self.p['linear_variance']
        out.twist.covariance[35] = self.p['yaw_rate_variance']
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WheelOdometry()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
