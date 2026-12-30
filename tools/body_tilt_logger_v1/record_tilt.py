#!/usr/bin/env python3
import argparse,csv,math,time,json
from pathlib import Path
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from sensor_msgs.msg import Imu
from tilt_math import body_angles,difference,mean_angle

def quat(q): return (q.x,q.y,q.z,q.w)

class Recorder(Node):
    def __init__(self,args,folder):
        super().__init__('body_tilt_recorder')
        self.args=args; self.folder=folder
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.start=None; self.prev=None; self.baseline=[]; self.zero=None
        self.count=0; self.rejected=0; self.last_rx=None; self.last_print=0
        self.file=(folder/'tilt.csv').open('w',newline='')
        self.writer=csv.writer(self.file)
        self.writer.writerow(['stamp_s','elapsed_s','phase','roll_deg','pitch_deg','tilt_deg','delta_roll_deg','delta_pitch_deg','sample_gap_s'])
        self.sub=self.create_subscription(Imu,args.topic,self.receive,qos_profile_sensor_data)
        self.timer=self.create_timer(2.,self.status)
        self.last_reason='Waiting for IMU / TF'
    def receive(self,msg):
        self.last_rx=time.monotonic()
        try:
            if msg.orientation_covariance[0]<0: raise ValueError('No orientation: use filtered IMU, not raw IMU')
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if stamp<=0 or (self.prev is not None and stamp<=self.prev): raise ValueError('non-increasing timestamp')
            tf=self.buffer.lookup_transform(self.args.base_frame,msg.header.frame_id,Time.from_msg(msg.header.stamp))
            roll,pitch,tilt=body_angles(quat(msg.orientation),quat(tf.transform.rotation))
            if not all(math.isfinite(v) for v in (roll,pitch,tilt)): raise ValueError('non-finite orientation')
        except (TransformException,ValueError) as exc:
            self.rejected+=1; self.last_reason=str(exc); return
        if self.start is None: self.start=stamp
        elapsed=stamp-self.start
        gap=0. if self.prev is None else stamp-self.prev
        self.prev=stamp
        if elapsed<self.args.baseline:
            self.baseline.append((roll,pitch)); phase='baseline'; dr=dp=''
        else:
            if self.zero is None:
                if not self.baseline: self.baseline=[(roll,pitch)]
                self.zero=[mean_angle([v[i] for v in self.baseline]) for i in (0,1)]
                print('READY: baseline complete. Start the trial. Ctrl+C ends recording.',flush=True)
            phase='trial'; dr=difference(roll,self.zero[0]); dp=difference(pitch,self.zero[1])
        self.writer.writerow([f'{stamp:.9f}',f'{elapsed:.6f}',phase,roll,pitch,tilt,dr,dp,gap])
        self.count+=1; self.last_reason='OK'
        if time.monotonic()-self.last_print>=1:
            self.file.flush(); self.last_print=time.monotonic()
            print(f'{phase}: t={elapsed:.1f}s Roll={roll:+.2f} Pitch={pitch:+.2f} Tilt={tilt:.2f} deg',flush=True)
    def status(self):
        if self.last_rx is None or time.monotonic()-self.last_rx>2:
            print('WAIT: no recent IMU. Check camera/filter nodes.',flush=True)
        elif self.last_reason!='OK': print('WAIT: '+self.last_reason,flush=True)
    def finish(self):
        self.file.flush(); self.file.close()
        (self.folder/'metadata.json').write_text(json.dumps({'topic':self.args.topic,'base_frame':self.args.base_frame,'baseline_seconds':self.args.baseline,'baseline_roll_pitch_deg':self.zero,'valid_samples':self.count,'rejected_samples':self.rejected,'note':'Angles estimated from filtered IMU and TF. ENU required. No motion commands sent.'},indent=2))

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--topic',default='/d435i/imu_filtered'); p.add_argument('--base-frame',default='base_link')
    p.add_argument('--baseline',type=float,default=5.); p.add_argument('--out',default=str(Path.home()/'ros2_ws/tilt_tests'))
    args=p.parse_args()
    if args.baseline<=0: p.error('--baseline must be >0')
    folder=Path(args.out).expanduser()/datetime.now().strftime('tilt_%Y%m%d_%H%M%S_%f'); folder.mkdir(parents=True)
    print(f'Output: {folder}\nKeep the vehicle stationary for baseline (5 s by default).',flush=True)
    rclpy.init(); node=Recorder(args,folder)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.finish(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    print(f'Saved: {folder / "tilt.csv"}')
    try:
        from plot_tilt import plot
        plot(folder/'tilt.csv')
    except Exception as exc: print(f'CSV saved; plot not generated: {exc}. Run plot_tilt.py later.')
if __name__=='__main__': main()
