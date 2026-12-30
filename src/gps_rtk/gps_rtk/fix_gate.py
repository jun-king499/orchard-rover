from collections import deque
from copy import deepcopy
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from ublox_ubx_msgs.msg import UBXNavStatus
from std_msgs.msg import String
from .quality import assess

class Gate(Node):
    def __init__(self):
        super().__init__('gps_fix_gate')
        self.margin=float(self.declare_parameter('lever_arm_allowance_m',1.0).value)
        if not 0<=self.margin<=10: raise ValueError('Invalid lever arm allowance')
        self.streak=0; self.required=5; self.last_fix_stamp=0.0; self.sigma=None
        self.raw_pub=self.create_publisher(NavSatFix,'/gps/validated_fix',10)
        self.pending=deque(maxlen=30); self.statuses=deque(maxlen=30)
        self.pub=self.create_publisher(NavSatFix,'/gps/filtered_fix',10)
        self.report=self.create_publisher(String,'/gps/gate_status',10)
        self.create_subscription(NavSatFix,'/fix',self.fix,qos_profile_sensor_data)
        self.create_subscription(UBXNavStatus,'/ubx_nav_status',self.status,qos_profile_sensor_data)
        self.last=time.monotonic(); self.reason='WAIT_FIX'; self.accepted=0; self.rejected=0
        self.create_timer(0.1,self.process)
        self.create_timer(1.0,self.report_state)
    @staticmethod
    def stamp(m): return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def fix(self,m): self.pending.append((m,time.monotonic())); self.last=time.monotonic()
    def status(self,m): self.statuses.append(m)
    def process(self):
        now=self.get_clock().now().nanoseconds*1e-9
        while self.pending:
            f,arrival=self.pending[0]
            # Allow status for same navigation epoch to arrive after fix.
            if time.monotonic()-arrival<0.35: return
            self.pending.popleft()
            s=min(self.statuses,key=lambda m:abs(self.stamp(m)-self.stamp(f))) if self.statuses else None
            if self.stamp(f)<=self.last_fix_stamp:
                self.reason='DUPLICATE_OR_REORDERED'; self.rejected+=1; continue
            if self.last_fix_stamp and self.stamp(f)-self.last_fix_stamp>1.5: self.streak=0
            self.last_fix_stamp=self.stamp(f)
            self.reason=assess(f,s,now)
            if f.header.frame_id!='gps_link': self.reason='UNEXPECTED_FRAME'
            if self.reason!='ACCEPT':
                self.streak=0; self.rejected+=1; continue
            self.streak+=1
            if self.streak<self.required:
                self.reason='WAIT_STABLE_FIXED'; self.rejected+=1; continue
            self.raw_pub.publish(f)
            out=deepcopy(f)
            # RTAB GPS callback does not apply an antenna TF lever arm.
            # Coarse prior only: sensor variance + 0.5m floor + offset allowance.
            for k in (0,4,8):
                out.position_covariance[k]=max(out.position_covariance[k],0.25)+self.margin**2
            out.position_covariance_type=3
            self.sigma=math.sqrt(max(out.position_covariance[k] for k in (0,4,8)))
            self.pub.publish(out); self.accepted+=1
    def report_state(self):
        reason='NO_RECENT_FIX' if time.monotonic()-self.last>1.5 else self.reason
        msg=String(); msg.data=f'{reason}; accepted={self.accepted}; rejected={self.rejected}; prior_sigma_m={self.sigma}; lever_arm_compensated=false'
        self.report.publish(msg)

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=Gate(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
