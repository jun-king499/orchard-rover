#!/usr/bin/env python3
import sys,math,time
from collections import OrderedDict
from fusion import Fusion,angle
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as Q
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rtabmap_msgs.msg import OdomInfo
from ublox_ubx_msgs.msg import UBXNavPVT
from tf2_ros import Buffer,TransformListener,TransformBroadcaster,TransformException

def stamp(m):return m.header.stamp.sec*1000000000+m.header.stamp.nanosec
class R(Node):
    def __init__(self,live):
        super().__init__('orchard_rtk_fusion')
        self.f=Fusion(fixed_only='--fixed-only' in sys.argv);self.live=live;self.b=Buffer();self.listener=TransformListener(self.b,self)
        self.br=TransformBroadcaster(self) if live else None
        self.out=self.create_publisher(Odometry,'/orchard/rtk_odom',10)
        self.status=self.create_publisher(String,'/orchard/rtk_fusion_status',10)
        self.d=[OrderedDict(),OrderedDict()];self.cache={};self.last=-1e20
        for typ,name,cb in [(Imu,'/d435i/imu_filtered',self.imu),(UBXNavPVT,'/ubx_nav_pvt',self.gps),(Odometry,'/vo/odom',lambda m:self.pair(0,m)),(OdomInfo,'/vo/odom_info',lambda m:self.pair(1,m))]:
            self.create_subscription(typ,name,cb,Q)
        self.create_timer(.5,self.report)
    def fresh(self,m):return -.10<=(self.get_clock().now().nanoseconds-stamp(m))*1e-9<=.65
    def tf(self,frame):
        if frame not in self.cache:
            try:self.cache[frame]=self.b.lookup_transform('base_link',frame,Time()).transform
            except TransformException:return None
        return self.cache[frame]
    def imu(self,m):
        if not self.fresh(m):return
        tr=self.tf(m.header.frame_id)
        if tr is None:return
        q=tr.rotation;v=m.angular_velocity
        w=2*(q.x*q.z-q.w*q.y)*v.x+2*(q.y*q.z+q.w*q.x)*v.y+(1-2*(q.x*q.x+q.y*q.y))*v.z
        self.f.imu(stamp(m)*1e-9,w)
    def gps(self,m):
        if m.header.frame_id!='gps_link' or not self.fresh(m):return
        tr=self.tf('gps_link')
        if tr is None:return
        self.f.arm=complex(tr.translation.x,tr.translation.y)
        fix_obj=getattr(m,'fix_type',None)
        if fix_obj is None:fix_obj=next((getattr(m,k) for k in m.get_fields_and_field_types() if hasattr(getattr(m,k),'fix_type')),None)
        z=self.f.gps(stamp(m)*1e-9,m.lat*1e-7,m.lon*1e-7,m.carr_soln.status,m.h_acc*.001,m.gnss_fix_ok and getattr(fix_obj,'fix_type',fix_obj)==3 and m.diff_soln
                     and (not self.f.fixed_only or getattr(m,'carr_soln_valid',True)))
        self.publish(z,m)
    def pair(self,k,m):
        s=stamp(m)
        if not self.fresh(m):return
        if k and m.lost:self.f.lost(s*1e-9)
        self.d[k][s]=m
        if len(self.d[k])>30:self.d[k].popitem(last=False)
        if s not in self.d[1-k]:return
        o,i=(d.pop(s) for d in self.d)
        if i.lost or o.header.frame_id!='odom' or o.child_frame_id!='base_link':return
        p=o.pose.pose.position;q=o.pose.pose.orientation
        if abs(sum(a*a for a in (q.x,q.y,q.z,q.w))-1)>.01:return
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.publish(self.f.vo(s*1e-9,complex(p.x,p.y),yaw),o)
    def publish(self,z,m):
        if not z:return
        _,p,y,v,w,mode=z
        o=Odometry();o.header.stamp=m.header.stamp;o.header.frame_id='odom';o.child_frame_id='base_link'
        o.pose.pose.position.x=p.real;o.pose.pose.position.y=p.imag
        q=o.pose.pose.orientation;q.z=math.sin(y/2);q.w=math.cos(y/2)
        o.twist.twist.linear.x=v.real;o.twist.twist.linear.y=v.imag;o.twist.twist.angular.z=w
        # Conservative nominal planar values; not a calibrated EKF covariance.
        for ix in (0,7,14,21,28,35):
            o.pose.covariance[ix]=(.04 if ix in (0,7,35) else 1e4)
            o.twist.covariance[ix]=(.09 if ix in (0,7,35) else 1e4)
        self.out.publish(o);self.last=time.monotonic()
        if self.br:
            tr=TransformStamped();tr.header=o.header;tr.child_frame_id=o.child_frame_id
            tr.transform.translation.x=p.real;tr.transform.translation.y=p.imag;tr.transform.rotation=q
            self.br.sendTransform(tr)
    def report(self):
        f=self.f;msg=String();msg.data=('STALE' if time.monotonic()-self.last>.7 else f.mode)+'; aligned='+str(f.align is not None)
        if f.fixed_only:msg.data+='; fixed_only=True'
        self.status.publish(msg)
if __name__=='__main__':
    rclpy.init(); n=R('--live-tf' in sys.argv)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node()
