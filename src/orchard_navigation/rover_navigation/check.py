import math
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry,OccupancyGrid
from tf2_ros import Buffer,TransformListener


def main():
    rclpy.init();n=Node('orchard_check_system')
    n.declare_parameter('odom_topic','/odom_rf2o');n.declare_parameter('require_map',True)
    messages={}
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    def take(k):return lambda m: messages.update({k:m})
    subs=[n.create_subscription(LaserScan,'/scan',take('scan'),qos_profile_sensor_data),
          n.create_subscription(Odometry,n.get_parameter('odom_topic').value,take('odom'),qos_profile_sensor_data),
          n.create_subscription(OccupancyGrid,'/map',take('map'),q)]
    tf=Buffer();listener=TransformListener(tf,n);end=time.monotonic()+10
    while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=0.1)
    failed=False
    for key in ('scan','odom'):
        m=messages.get(key)
        if m is None:print('FAIL no',key);failed=True;continue
        age=(n.get_clock().now().nanoseconds-Time.from_msg(m.header.stamp).nanoseconds)/1e9
        print(key,'frame=',m.header.frame_id,'age=',round(age,3))
        if not -0.2<=age<=1.0:failed=True;print('FAIL stale timestamp')
    if 'scan' in messages:
        s=messages['scan'];expected=round((s.angle_max-s.angle_min)/s.angle_increment)+1 if s.angle_increment>0 else -1
        if len(s.ranges)!=expected:failed=True;print('FAIL scan count',len(s.ranges),'expected',expected)
    require=n.get_parameter('require_map').value
    if require:
        m=messages.get('map')
        if m is None or not m.info.width or not m.info.height:failed=True;print('FAIL map missing or empty')
        else:print('Map:',m.info.width,m.info.height,'resolution=',m.info.resolution)
    for parent,child in [('odom','laser_frame')]+([('map','base_link')] if require else []):
        try:tf.lookup_transform(parent,child,Time());print('TF OK',parent,'->',child)
        except Exception as e:failed=True;print('TF FAIL',str(e))
    print('FAIL' if failed else 'PASS (input/TF check only; not a navigation safety certification)')
    n.destroy_node();rclpy.shutdown()
    raise SystemExit(1 if failed else 0)

if __name__=='__main__':main()
