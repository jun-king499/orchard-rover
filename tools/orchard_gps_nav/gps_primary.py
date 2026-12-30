#!/usr/bin/env python3
"""Planar shadow estimator. No TF, drive commands, or bridge publications."""
import math as M, json, time
from pathlib import Path
from collections import OrderedDict
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as Q
from tf2_ros import Buffer,TransformListener,TransformException
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from rtabmap_msgs.msg import OdomInfo
from ublox_ubx_msgs.msg import UBXNavPVT
from std_msgs.msg import String
def rot(a):return complex(M.cos(a),M.sin(a))
def wrap(a):return M.atan2(M.sin(a),M.cos(a))
def yaw(q):return M.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def projected(c,lat,lon,y):
    a=M.radians(c['lat']);v=(1-.00669438*M.sin(a)**2)**.5
    e=M.radians(lon-c['lon'])*6378137/v*M.cos(a)
    n=M.radians(lat-c['lat'])*6378137*(1-.00669438)/v**3
    return complex(c['ant_x'],c['ant_y'])+rot(M.radians(c['deg']))*complex(e,n)-rot(y)*complex(c['arm_x'],c['arm_y'])
class Shadow(Node):
    def __init__(self):
        super().__init__('orchard_gps_primary_shadow')
        self.c=json.loads(Path(__file__).with_name('anchor.json').read_text())
        self.buf=Buffer();self.tl=TransformListener(self.buf,self)
        self.p=self.y=self.mount=self.vo=None; self.it=self.gt=self.ot=-1e10
        self.mode='WAIT_HEADING';self.pending=[OrderedDict(),OrderedDict()]
        self.pub=self.create_publisher(PoseStamped,'/orchard/gps_primary_pose',10)
        self.st=self.create_publisher(String,'/orchard/gps_primary_status',10)
        for typ,name,cb in [(Imu,'/d435i/imu_filtered',self.imu),(UBXNavPVT,'/ubx_nav_pvt',self.gps),(Odometry,'/vo/odom',lambda m:self.pair(0,m)),(OdomInfo,'/vo/odom_info',lambda m:self.pair(1,m))]:
            self.create_subscription(typ,name,cb,Q)
        self.create_timer(.5,self.report)
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def fresh(self,m):return -.10<=self.now()-stamp(m)<=.65
    def report(self):
        s=String();s.data=self.mode if self.p is None or self.now()-self.ot<.8 else 'STALE';self.st.publish(s)
    def imu(self,m):
        t=stamp(m)
        if not self.fresh(m) or t<=self.it:return
        try:
            if self.mount is None:self.mount=self.buf.lookup_transform('base_link',m.header.frame_id,Time()).transform.rotation
            if self.y is None or (self.it>0 and t-self.it>.35):
                tr=self.buf.lookup_transform('map','base_link',Time())
                if not self.fresh(tr):self.y=None;self.mode='WAIT_HEADING';return
                self.y=yaw(tr.transform.rotation)
        except TransformException:return
        q=self.mount;v=m.angular_velocity
        w=2*(q.x*q.z-q.w*q.y)*v.x+2*(q.y*q.z+q.w*q.x)*v.y+(1-2*(q.x*q.x+q.y*q.y))*v.z
        if not M.isfinite(w) or abs(w)>2:return
        if t-self.it<.35:self.y=wrap(self.y+w*(t-self.it))
        self.it=t
    def emit(self,m,p,mode):
        t=stamp(m)
        if t<=self.ot:return
        o=PoseStamped();o.header.stamp=m.header.stamp;o.header.frame_id='map'
        o.pose.position.x=p.real;o.pose.position.y=p.imag
        o.pose.orientation.z=M.sin(self.y/2);o.pose.orientation.w=M.cos(self.y/2)
        self.pub.publish(o);self.p=p;self.ot=t;self.mode=mode
    def gps(self,m):
        t=stamp(m);k=m.carr_soln.status
        if not self.fresh(m) or self.y is None or abs(t-self.it)>.35 or t<=self.ot or m.header.frame_id!='gps_link':return
        if not (m.gnss_fix_ok and m.diff_soln and k in (1,2) and 0<m.h_acc<=(120 if k==2 else 180)):return
        lat,lon=m.lat*1e-7,m.lon*1e-7
        if not (-90<lat<90 and -180<lon<180):return
        p=projected(self.c,lat,lon,self.y)
        if self.p is None:
            try:tr=self.buf.lookup_transform('map','base_link',Time())
            except TransformException:return
            v=tr.transform.translation
            if not self.fresh(tr) or abs(p-complex(v.x,v.y))>.5:self.mode='CHECK_MAP_ANCHOR';return
        elif abs(p-self.p)>.12+.4*min(t-self.ot,1.):return
        self.gt=t;self.emit(m,p,'GPS_FIXED' if k==2 else 'GPS_FLOAT')
    def pair(self,k,m):
        if not self.fresh(m):return
        key=(m.header.stamp.sec,m.header.stamp.nanosec);d=self.pending
        d[k][key]=m
        if len(d[k])>25:d[k].popitem(last=False)
        if k and m.lost:self.vo=None
        if key not in d[1-k]:return
        o,i=[x.pop(key) for x in d];t=stamp(o)
        if i.lost or self.y is None or abs(t-self.it)>.35 or o.header.frame_id!='odom' or o.child_frame_id!='base_link':self.vo=None;return
        v=o.pose.pose;q=v.orientation;p=complex(v.position.x,v.position.y)
        if not all(map(M.isfinite,(p.real,p.imag,q.x,q.y,q.z,q.w))) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.02:self.vo=None;return
        a=yaw(q);old=self.vo;self.vo=(t,p,a)
        if old is None:return
        s,b,h=old;dt=t-s
        if not (0<dt<.45 and abs(p-b)<.04+.45*dt and abs(wrap(a-h))<.05+dt):return
        if self.p is not None and .45<t-self.gt<=1.5 and t>self.ot:
            self.emit(o,self.p+(p-b)*rot(self.y-a),'RGBD_SHORT')
if __name__=='__main__':
    rclpy.init();n=Shadow()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node()
