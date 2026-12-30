import time,math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,Imu,LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer,TransformListener


def main():
    rclpy.init();n=Node('orchard_rgbd_check')
    n.declare_parameter('use_lidar',False);n.declare_parameter('use_imu',True)
    topics={'rgb':('/camera/camera/color/image_raw',Image),'depth':('/camera/camera/aligned_depth_to_color/image_raw',Image),
            'camera_info':('/camera/camera/color/camera_info',CameraInfo),'odom':('/vo/odom',Odometry)}
    if n.get_parameter('use_imu').value:topics['imu']=('/d435i/imu_filtered',Imu)
    if n.get_parameter('use_lidar').value:topics['scan']=('/scan',LaserScan)
    data={};count={};subs=[]
    def receive(k,m):data[k]=m;count[k]=count.get(k,0)+1
    for k,(topic,kind) in topics.items():subs.append(n.create_subscription(kind,topic,lambda m,k=k:receive(k,m),qos_profile_sensor_data))
    tf=Buffer();listener=TransformListener(tf,n)
    deadline=time.monotonic()+10
    while rclpy.ok() and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
    failed=False
    for key,(topic,_) in topics.items():
        m=data.get(key)
        if m is None:print('FAIL missing',topic);failed=True;continue
        age=(n.get_clock().now().nanoseconds-Time.from_msg(m.header.stamp).nanoseconds)/1e9
        print(key,round(count[key]/10,1),'Hz observed, age=',round(age,3),'frame=',m.header.frame_id)
        if not -.2<=age<=2.:failed=True;print('FAIL stale timestamp')
        if key in ('rgb','depth'):print('  image:',m.width,m.height,m.encoding)
        if key=='camera_info' and m.k[0]<=0:failed=True;print('FAIL invalid intrinsics')
        if key=='odom':
            q=m.pose.pose.orientation
            if q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<.25:failed=True;print('FAIL odometry lost (invalid quaternion)')
    if 'rgb' in data and 'depth' in data:
        a=data['rgb'];b=data['depth']
        if (a.width,a.height)!=(b.width,b.height):failed=True;print('FAIL aligned depth and RGB sizes differ')
    for parent,child in [('odom','base_link'),('map','base_link')]:
        try:tf.lookup_transform(parent,child,Time());print('TF OK',parent,'->',child)
        except Exception as e:failed=True;print('TF FAIL',e)
    print('PASS inputs/TF only; inspect actual 3D geometry and tracking' if not failed else 'FAIL: inspect missing input or tracking')
    n.destroy_node();rclpy.shutdown();raise SystemExit(1 if failed else 0)

if __name__=='__main__':main()
