"""QoS adapter only. Pose/twist/covariance unchanged, and no TF publisher."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry


def valid(msg):
    p=msg.pose.pose.position;q=msg.pose.pose.orientation
    values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w,msg.twist.twist.linear.x,msg.twist.twist.angular.z]
    return all(math.isfinite(v) for v in values) and q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w>0.25

class Relay(Node):
    def __init__(self):
        super().__init__('rtabmap_odom_qos_relay')
        self.pub=self.create_publisher(Odometry,'/odom',10)
        self.sub=self.create_subscription(Odometry,'/vo/odom',self.receive,qos_profile_sensor_data)
    def receive(self,msg):
        if valid(msg):self.pub.publish(msg)

def main():
    rclpy.init();n=Relay()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
