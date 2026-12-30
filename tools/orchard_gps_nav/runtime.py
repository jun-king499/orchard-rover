"""GPS-primary first-run profile: initial bearing from RViz, planar odom axes parallel to map."""
from gps_primary import *
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import statistics, hashlib

def durable():return QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
class Live(Shadow):
    def __init__(self):
        super().__init__()
        self.seed=None;self.bias=None; self.samples=[];self.w=0.;self.v=0j
        self.count=0;self.prev=None;self.prevk=None;self.active=False
        self.od=self.create_publisher(Odometry,'/orchard/gps_odom',10)
        self.static=StaticTransformBroadcaster(self); self.dynamic=TransformBroadcaster(self)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.initial,10)
        self.mp=self.create_publisher(OccupancyGrid,'/map',durable())
        folder=Path(__file__).parent
        raw=(folder/'grid.cdr').read_bytes()
        if hashlib.sha256(raw).hexdigest()!=(folder/'grid.sha256').read_text().strip():raise ValueError('saved grid checksum mismatch')
        grid=deserialize_message(raw,OccupancyGrid);grid.header.stamp=self.get_clock().now().to_msg();self.mp.publish(grid)
        tr=TransformStamped();tr.header.frame_id='map';tr.child_frame_id='odom';tr.header.stamp=grid.header.stamp;tr.transform.rotation.w=1.;self.static.sendTransform(tr)
        self.mode='WAIT_INITIALPOSE'
    def initial(self,m):
        if self.active:return # no pose resets while driving
        if m.header.frame_id!='map' or not self.fresh(m):return
        p=m.pose.pose;q=p.orientation
        if not all(map(M.isfinite,[p.position.x,p.position.y,q.x,q.y,q.z,q.w])) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01:return
        self.seed=complex(p.position.x,p.position.y);self.y=yaw(q)
        self.samples=[];self.bias=None;self.count=0;self.prev=None;self.mode='KEEP_STILL'
    def imu(self,m):
        t=stamp(m)
        if not self.fresh(m) or t<=self.it or self.y is None:return
        if self.mount is None:
            try:self.mount=self.buf.lookup_transform('base_link',m.header.frame_id,Time()).transform.rotation
            except TransformException:return
        q=self.mount;v=m.angular_velocity
        w=2*(q.x*q.z-q.w*q.y)*v.x+2*(q.y*q.z+q.w*q.x)*v.y+(1-2*(q.x*q.x+q.y*q.y))*v.z
        if not M.isfinite(w) or abs(w)>2:return
        dt=t-self.it;self.it=t
        if self.active and dt>.35:
            self.seed=self.y=self.p=self.bias=self.vo=None;self.active=False;self.gt=self.ot=-1e10
            self.mode='WAIT_INITIALPOSE';return
        if self.bias is None:
            if abs(w)>.04 or dt>.15:self.samples.clear()
            if abs(w)<=.04:self.samples.append((t,w))
            if len(self.samples)>10 and t-self.samples[0][0]>=2:
                self.bias=statistics.median(x for _,x in self.samples);self.mode='WAIT_GPS'
            return
        self.w=w-self.bias
        if dt<.35:self.y=wrap(self.y+self.w*dt)
    def gps(self,m):
        t=stamp(m);k=m.carr_soln.status
        if self.y is None or self.bias is None or not self.fresh(m) or t<=self.ot or abs(t-self.it)>.35 or m.header.frame_id!='gps_link':return
        fix=next((getattr(m,f) for f in m.get_fields_and_field_types() if hasattr(getattr(m,f),'fix_type')),None)
        if not(m.gnss_fix_ok and m.diff_soln and getattr(fix,'fix_type',None)==3 and k in (1,2) and 0<m.h_acc<=(120 if k==2 else 180)):self.count=0;return
        lat,lon=m.lat*1e-7,m.lon*1e-7
        if not(-90<lat<90 and -180<lon<180):return
        p=projected(self.c,lat,lon,self.y)
        if self.p is None and abs(p-self.seed)>.50:self.mode='CHECK_MAP_ANCHOR';self.count=0;return
        if self.p is not None and abs(p-self.p)>.10+.30*min(1,t-self.ot):self.count=0;return
        if self.prev and t<=self.prev[0]:return
        if not self.prev or t-self.prev[0]>.6 or abs(p-self.prev[1])>.10+.30*(t-self.prev[0]) or k!=self.prevk:self.count=0
        self.count+=1;self.prev=(t,p);self.prevk=k
        if self.count<3:return
        self.active=True;self.gt=t;self.emit(m,p,'GPS_FIXED' if k==2 else 'GPS_FLOAT')
    def emit(self,m,p,mode):
        t=stamp(m)
        if not self.active or t<=self.ot:return
        dt=t-self.ot
        self.v=.65*self.v+.35*(p-self.p)*rot(-self.y)/dt if self.p is not None and .03<dt<.65 else 0j
        super().emit(m,p,mode)
        o=Odometry();o.header.frame_id='odom';o.header.stamp=m.header.stamp;o.child_frame_id='base_link'
        o.pose.pose.position.x=p.real;o.pose.pose.position.y=p.imag
        q=o.pose.pose.orientation;q.z=M.sin(self.y/2);q.w=M.cos(self.y/2)
        o.twist.twist.linear.x=self.v.real;o.twist.twist.linear.y=self.v.imag;o.twist.twist.angular.z=self.w
        for i in (0,7,14,21,28,35):
            o.pose.covariance[i]=.04 if i in (0,7,35) else 1e4
            o.twist.covariance[i]=.09 if i in (0,7,35) else 1e4
        tr=TransformStamped();tr.header=o.header;tr.child_frame_id='base_link';tr.transform.rotation=q;tr.transform.translation.x=p.real;tr.transform.translation.y=p.imag
        self.dynamic.sendTransform(tr);self.od.publish(o)

if __name__=='__main__':
    rclpy.init();n=Live()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node()
