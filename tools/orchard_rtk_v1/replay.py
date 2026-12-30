"""Offline reader for the two project's little-endian Humble CDR bag schemas only."""
import sqlite3,struct,sys,math
from collections import Counter
from pathlib import Path
from fusion import Fusion
def run(path,mask=None,bench=False):
    f=Fusion()
    db=sqlite3.connect(Path(path).resolve().as_uri()+'?mode=ro',uri=True)
    lost={}; poses={}; stats=Counter(); outputs=[];start=None
    for name,rx,b in db.execute('select name,timestamp,data from messages join topics on topic_id=topics.id order by timestamp'):
        if name not in ('/vo/odom_info','/vo/odom','/ubx_nav_pvt','/d435i/imu_filtered'):continue
        assert b[:2]==b'\0\1'
        sec,ns,n=struct.unpack_from('<iII',b,4);t=sec+ns*1e-9
        if start is None:start=t
        elapsed=t-start
        if not -.1<=rx*1e-9-t<=.65:continue
        z=None
        if name.endswith('imu_filtered'):
            assert b[16:16+n].rstrip(b'\0')==b'camera_imu_optical_frame'
            f.imu(t,-struct.unpack_from('<d',b,156)[0]) # gyro y, body z = -optical y
        elif name.endswith('pvt'):
            assert n==9 and len(b)==128
            lon,lat=struct.unpack_from('<ii',b,64)
            z=f.gps(t,lat*1e-7,lon*1e-7,b[57],struct.unpack_from('<I',b,80)[0]*.001,b[52]==3 and b[53] and b[54])
            if bench and f.align is None and f.g is not None and f.y is not None:
                # Static replay ONLY: translation anchored at first sample, arbitrary zero grid rotation.
                f.align=(1,f.p+f.arm*complex(math.cos(f.y),math.sin(f.y))-f.g)
        else:
            if mask and mask[0]<=elapsed<mask[1]:continue
            if name.endswith('info'):
                lost[t]=bool(b[16+n])
                if lost[t]:f.lost(t)
            else:
                assert n==5 and len(b)==724
                x,y,_,qx,qy,qz,qw=struct.unpack_from('<7d',b,44)
                poses[t]=complex(x,y),math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
            if t in poses and t in lost:
                p,y=poses.pop(t)
                if not lost.pop(t):z=f.vo(t,p,y)
        if z:outputs.append(z);stats[z[-1]]+=1
    print(Path(path).name,'mask',mask,'static_fixture',bench,dict(stats),'aligned',bool(f.align))
    if outputs:
        print('max displacement / step / gap:',*(round(x,4) for x in (max(abs(q[1]-outputs[0][1]) for q in outputs), max(abs(a[1]-b[1]) for a,b in zip(outputs,outputs[1:])),max(b[0]-a[0] for a,b in zip(outputs,outputs[1:])))))
        j=next((j for j,q in enumerate(outputs) if q[-1]!='RGBD_ALIGNING'),len(outputs))
        if len(outputs)-j>1: print('after alignment max stamp gap',round(max(b[0]-a[0] for a,b in zip(outputs[j:],outputs[j+1:])),4))
        print('mode changes:',[(round(q[0]-start,2),q[-1]) for j,q in enumerate(outputs) if j==0 or outputs[j-1][-1]!=q[-1]][:45])
    db.close()
if __name__=='__main__':
    run(sys.argv[1]);run(sys.argv[1],(8,18),True);run(sys.argv[2]);run(sys.argv[2],(36,42))
