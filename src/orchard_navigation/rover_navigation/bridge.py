"""Forward-only 4WS bridge using existing Arduino ASCII V/S/E/T protocol."""
import math
import time
from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy
import serial
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState,LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener
from rover_navigation.core import ackermann,parse_telemetry,Watchdog


ZERO = 'V 0 0 0 0 0 0\n'
STOP = ZERO + 'E 0\n'


class Bridge(Node):
    def __init__(self):
        super().__init__('orchard_vehicle_bridge')
        defaults={'serial_port':'/dev/ttyACM0','baud_rate':115200,'wheel_radius_m':0.13,
                  'wheel_track_m':1.0,'wheel_base_m':1.1,'steer_limit_deg':47.73,
                  'max_wheel_rpm':20.0,'max_speed_mps':0.12,'minimum_turning_radius':1.1,
                  'command_timeout_s':0.5,'sensor_timeout_s':0.8,
                  'odometry_topic':'/odom_rf2o','require_map_tf':True,'tf_auto_resume':False}
        for k,v in defaults.items():self.declare_parameter(k,v)
        self.p={k:self.get_parameter(k).value for k in defaults}
        self.ser=serial.Serial(self.p['serial_port'],self.p['baud_rate'],timeout=0,write_timeout=0.1)
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.buffer=b'';self.last_rx=self.last_scan=self.last_odom=None
        self.v=self.w=0.0;self.last_reason='disabled';self.phase='off';self.test_only=False;self.mega_enabled=None;self.cmd_sub=None
        self.goal=self.fb_goal=self.motion_goal=self.resume_goal=None
        self.fb_at=self.cmd_at=self.raw_at=-math.inf
        self.resume_phase=None; self.cap=False; self.moving=False
        self.last_pose=None; self.resume_ref=None
        self.angles=[]; self.rpms=[]
        if self.p['tf_auto_resume']:
            q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.goal_status,q)
            self.create_subscription(NavigateToPose.Impl.FeedbackMessage,'/navigate_to_pose/_action/feedback',self.goal_feedback,1)
            self.create_subscription(Twist,'/cmd_vel_nav',self.raw_cmd,1)
            self.send('TF_CAP\n')
        self.watch=Watchdog(self.p['command_timeout_s'])
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.joints=self.create_publisher(JointState,'/joint_states',10)
        self.status=self.create_publisher(String,'/orchard/drive_status',10)
        self.create_subscription(Bool,'/rover_enable',self.enable,10)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,self.p['odometry_topic'],self.odom,10)
        self.create_service(Trigger,'/orchard/stop',self.stop_service)
        self.send('V 0 0 0 0 0 0\nE 0\n')
        self.create_service(Trigger,'/orchard/test_drive_ready',self.test_ready)
        self.timer=self.create_timer(0.05,self.tick)
        self.create_timer(1.0,self.publish_status)
        self.get_logger().info('Bridge disabled. Enable using /rover_enable only after sensors and localization are ready.')
    def send(self,lines):
        try:
            data=lines.encode('ascii')
            if self.ser.write(data)!=len(data):raise OSError('partial serial write')
            return True
        except (serial.SerialException,serial.SerialTimeoutException,OSError) as e:
            self.watch.armed=False
            self.get_logger().error('Serial write failed: '+str(e))
            return False
    def goal_status(self,msg):
        live=[s for s in msg.status_list if s.status in (1,2,3)]
        self.goal=bytes(live[0].goal_info.goal_id.uuid) if len(live)==1 and live[0].status==2 else None
        if self.resume_goal is not None and self.goal!=self.resume_goal:
            self.disarm('goal changed or ended during recovery')
    def goal_feedback(self,msg):
        self.fb_goal=bytes(msg.goal_id.uuid)
        self.fb_at=time.monotonic()
    def raw_cmd(self,msg):
        if math.isfinite(msg.linear.x) and msg.linear.x>0:
            self.raw_at=time.monotonic()
        else:self.raw_at=-math.inf
    def live_goal(self,now):
        return self.goal is not None and self.fb_goal==self.goal and now-self.fb_at<0.75
    def command(self,msg):
        if self.resume_phase not in (None,'align','released'):return
        if self.phase!='ready' or self.test_only:return
        if not all(math.isfinite(v) for v in (msg.linear.x,msg.angular.z)):
            self.watch.armed=False;return
        self.v,self.w=msg.linear.x,msg.angular.z
        self.cmd_at=time.monotonic()
        self.watch.command(self.cmd_at)
    def stamp_fresh(self,stamp):
        age=(self.get_clock().now().nanoseconds-Time.from_msg(stamp).nanoseconds)/1e9
        return -0.2<=age<=self.p['sensor_timeout_s']
    def scan(self,msg):
        if self.stamp_fresh(msg.header.stamp) and any(math.isfinite(v) and msg.range_min<=v<=msg.range_max for v in msg.ranges):
            self.last_scan=time.monotonic()
    def odom(self,msg):
        if self.stamp_fresh(msg.header.stamp) and all(math.isfinite(v) for v in (msg.twist.twist.linear.x,msg.twist.twist.angular.z)):
            self.last_odom=time.monotonic()
    def healthy(self):
        now=time.monotonic()
        for label,t in [('Arduino telemetry',self.last_rx),('LiDAR',self.last_scan),('odometry',self.last_odom)]:
            if t is None or now-t>self.p['sensor_timeout_s']:return False,label+' stale'
        if self.p['require_map_tf']:
            try:
                tf=self.tf.lookup_transform('map','base_link',Time())
                if not self.stamp_fresh(tf.header.stamp):
                    if Time.from_msg(tf.header.stamp).nanoseconds>self.get_clock().now().nanoseconds:
                        return False,'map TF in future'
                    return False,'map TF stale'
                t,q=tf.transform.translation,tf.transform.rotation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                if not all(math.isfinite(x) for x in (t.x,t.y,yaw)):return False,'invalid TF'
                self.last_pose=(t.x,t.y,yaw)
            except Exception:return False,'map TF missing (set 2D Pose Estimate)'
        return True,'ready'
    def disarm(self,reason):
        self.resume_phase=self.resume_goal=self.motion_goal=None;self.moving=False
        self.cmd_at=self.raw_at=-math.inf
        self.phase='off';self.test_only=False;self.mega_enabled=None;self.v=self.w=0.0
        self.watch.arm(False,False)
        if self.cmd_sub is not None:
            self.destroy_subscription(self.cmd_sub)
            self.cmd_sub=None
        sent=self.send(STOP)
        self.last_reason=reason if sent else 'serial failure; use physical stop'
        self.get_logger().info(self.last_reason)
        return sent

    def begin(self,test_only):
        if self.phase!='off':return False,'already active'
        if self.p['tf_auto_resume'] and (not self.cap or not self.p['require_map_tf']):
            return False,'TF hold firmware acknowledgement and map TF required'
        ok,why=self.healthy()
        if not ok:return False,why
        if self.mega_enabled!=0:return False,'waiting for Mega disabled telemetry'
        self.watch.arm(True,True);self.v=self.w=0.0
        self.phase='start';self.test_only=test_only
        self.started=self.last_tick=time.monotonic()
        self.last_reason='arming: neutral only'
        if not self.send('E 1\n'+ZERO):
            self.disarm('serial failure');return False,self.last_reason
        return True,self.last_reason

    def enable(self,msg):
        if not msg.data:self.disarm('disabled');return
        ok,reason=self.begin(False)
        self.get_logger().info(reason)

    def test_ready(self,req,res):
        res.success,res.message=self.begin(True)
        return res

    def stop_service(self,req,res):
        res.success=self.disarm('stop requested')
        res.message='stop sent' if res.success else 'serial unavailable; use physical stop'
        return res

    def receive_line(self,line):
        if line=='# TF_HOLD_V1':self.cap=True
        if line=='# TF_HELD' and self.resume_phase=='ack':self.resume_phase='held'
        if line=='# TF_RELEASED' and self.resume_phase=='release':
            self.resume_phase='released';self.v=self.w=0.;self.cmd_at=self.raw_at=-math.inf
        if self.phase=='start' and line=='# ENABLED - ESC NEUTRAL ARMING':
            self.phase='neutral'
        elif self.phase=='neutral' and line=='# ESC ARMING COMPLETE - WAIT V ZERO':
            self.phase='wait_ack'
        elif self.phase=='wait_ack' and line=='# DRIVE READY - ZERO V CONFIRMED':
            self.phase='confirmed'
        elif self.phase in ('ready','confirmed') and line.startswith(('# WATCHDOG','# DISABLED','# READY SAFE')):
            self.disarm('Mega stopped; re-enable required')

    def read_serial(self):
        try:self.buffer+=self.ser.read(min(self.ser.in_waiting,8192))
        except (serial.SerialException,OSError):self.watch.armed=False;return
        if len(self.buffer)>16384:self.buffer=b'';self.watch.armed=False;return
        while b'\n' in self.buffer:
            raw,self.buffer=self.buffer.split(b'\n',1)
            try:line=raw.decode('ascii').strip()
            except UnicodeDecodeError:continue
            self.receive_line(line)
            parsed=parse_telemetry(line)
            if parsed is None:continue
            rpm,deg,self.mega_enabled=parsed;self.angles=deg;self.rpms=rpm
            if self.phase in ('ready','confirmed') and not self.mega_enabled:self.disarm('Mega disabled')
            self.last_rx=time.monotonic()
            msg=JointState();msg.header.stamp=self.get_clock().now().to_msg()
            msg.name=['wheel_FL','wheel_FR','wheel_ML','wheel_MR','wheel_RL','wheel_RR','steer_FL','steer_FR','steer_RL','steer_RR']
            msg.velocity=[v*2*math.pi/60 for v in rpm]+[0.0]*4
            msg.position=[0.0]*6+[math.radians(v) for v in deg]
            self.joints.publish(msg)
    def hold_start(self,now):
        self.resume_goal=self.goal; self.resume_ref=self.last_pose
        self.resume_phase='ack';self.hold_at=now;self.good_since=None
        self.aligned_since=None;self.moving=False;self.v=self.w=0.
        self.cmd_at=self.raw_at=-math.inf
        if self.cmd_sub is not None:
            self.destroy_subscription(self.cmd_sub);self.cmd_sub=None
        if not self.send('TF_HOLD\n'+ZERO):self.disarm('hold write failed')
        else:self.last_reason='TF pause: traction neutral'
    def hold_tick(self,now,ok,why):
        s=self.resume_phase
        if (not self.watch.armed or self.mega_enabled!=1 or not self.live_goal(now)
            or self.resume_goal!=self.goal or now-self.hold_at>=4.
            or (s=='ack' and now-self.hold_at>0.35)
            or (not ok and (why!='map TF stale' or s in ('release','released')))):
            self.disarm('recovery interrupted: '+why);return
        if not ok or s=='ack':
            if s=='align':self.disarm('TF unstable during alignment');return
            self.good_since=None
        else:
            x,y,a=self.last_pose;xx,yy,aa=self.resume_ref
            if math.hypot(x-xx,y-yy)>0.15 or abs(math.remainder(a-aa,2*math.pi))>math.radians(10):
                self.disarm('localization jumped');return
            if self.good_since is None:self.good_since=now
            stopped=(len(self.rpms)==6 and max(map(abs,self.rpms))<=0.5 and now-self.last_rx<0.2)
            if s=='held' and now-self.good_since>=1. and stopped:
                self.resume_phase='align';self.align_at=now
                self.raw_at=self.cmd_at=-math.inf
                self.cmd_sub=self.create_subscription(Twist,'/cmd_vel',self.command,1)
                self.last_reason='TF recovered: waiting for fresh forward command and steering'
            if s in ('align','released'):
                valid=(stopped and self.v>=0.002 and now-self.cmd_at<min(.25,self.watch.timeout)
                       and now-self.raw_at<min(.25,self.watch.timeout) and self.cmd_at>=self.align_at)
                if not valid:
                    self.aligned_since=None
                else:
                    rpm,angles=ackermann(self.v,self.w,self.p['wheel_track_m'],self.p['wheel_base_m'],
                        self.p['wheel_radius_m'],self.p['steer_limit_deg'],self.p['max_wheel_rpm'],
                        self.p['max_speed_mps'],self.p['minimum_turning_radius'])
                    aligned=len(self.angles)==4 and max(abs(a-b) for a,b in zip(angles,self.angles))<=2.
                    if not aligned:self.aligned_since=None
                    elif self.aligned_since is None:self.aligned_since=now
                    if not self.send('S '+' '.join(f'{a:.2f}' for a in angles)+'\n'):
                        self.disarm('steering write failed');return
                    if aligned and now-self.aligned_since>=.20:
                        if s=='align':
                            if not self.send('TF_RELEASE\n'):self.disarm('release write failed');return
                            self.resume_phase='release'
                        else:
                            # First resumed V uses exactly the target whose measured angles passed.
                            if not self.send('V '+' '.join(f'{v:.2f}' for v in rpm)+'\n'):
                                self.disarm('resume write failed');return
                            self.resume_phase=None;self.last_reason='resumed'
                            self.moving=True;self.motion_goal=self.goal;return
        if not self.send(ZERO):self.disarm('serial failure')
    def tick(self):
        self.read_serial();ok,why=self.healthy()
        now=time.monotonic()
        if self.phase=='off':
            if not ok:self.last_reason=why
            elif self.last_reason.endswith(' stale') or self.last_reason.startswith('map TF missing'):
                self.last_reason='disabled; re-enable if needed'
            if not self.send(STOP):self.last_reason='serial failure'
            return
        if self.p['tf_auto_resume'] and self.phase=='ready' and self.watch.armed and now-self.last_tick<self.watch.timeout:
            if self.resume_phase is not None:
                self.last_tick=now;self.hold_tick(now,ok,why);return
            if (not ok and why=='map TF stale' and self.moving and self.live_goal(now)
                and self.resume_goal is None and self.motion_goal==self.goal and self.last_pose is not None
                and now-self.cmd_at<self.watch.timeout and self.mega_enabled==1):
                self.last_tick=now;self.hold_start(now);return
        if not ok or not self.watch.armed or now-self.last_tick>=self.watch.timeout:
            self.disarm(why if not ok else 'watchdog stop');return
        self.last_tick=now
        if self.phase!='ready':
            if now-self.started>5.0:
                self.disarm('arming timeout: no confirmed drive ready');return
            if self.phase=='confirmed' and self.mega_enabled==1 and now-self.started>=2.0:
                if self.test_only:
                    self.disarm('stationary test: DRIVE READY confirmed; stop sent');return
                self.phase='ready';self.ready_at=now
                self.watch.arm(True,True)
                # New volatile reader: pre-READY samples are not replayed.
                self.cmd_sub=self.create_subscription(Twist,'/cmd_vel',self.command,1)
                self.last_reason='drive ready; waiting for new command'
            if not self.send(ZERO):self.disarm('serial failure')
            return
        if not self.watch.step(now,ok):
            if not self.watch.armed or now-self.ready_at>5.0:
                self.disarm('command timeout; re-enable required')
            elif not self.send(ZERO):self.disarm('serial failure')
            return
        rpm,deg=ackermann(self.v,self.w,self.p['wheel_track_m'],self.p['wheel_base_m'],
                         self.p['wheel_radius_m'],self.p['steer_limit_deg'],self.p['max_wheel_rpm'],
                         self.p['max_speed_mps'],self.p['minimum_turning_radius'])
        if self.send('S '+' '.join(f'{v:.2f}' for v in deg)+'\nV '+' '.join(f'{v:.2f}' for v in rpm)+'\n'):
            self.last_reason='enabled'
            self.moving=max(rpm)>0
            self.motion_goal=self.goal if self.live_goal(now) else None
        else:self.disarm('serial failure')
    def publish_status(self):
        msg=String();msg.data=self.last_reason;self.status.publish(msg)
    def destroy_node(self):
        try:self.send('V 0 0 0 0 0 0\nE 0\n');self.ser.close()
        finally:super().destroy_node()


def main():
    rclpy.init();node=None
    try:
        node=Bridge();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
