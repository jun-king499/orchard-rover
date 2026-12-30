"""Host test of runtime callbacks without ROS transport."""
import ast,json,math as M,statistics
from pathlib import Path
from types import SimpleNamespace as S
def take(file,cond):
    tree=ast.parse(Path(file).read_text());tree.body=[i for i in tree.body if cond(i)]
    exec(compile(tree,file,'exec'),globals())
take('gps_primary.py',lambda i:isinstance(i,ast.FunctionDef))
class Shadow:pass
take('runtime.py',lambda i:isinstance(i,ast.ClassDef))
n=object.__new__(Live);n.c=json.loads(Path('anchor.json').read_text());n.y=n.seed=n.p=n.bias=n.prev=n.vo=None;n.samples=[];n.it=n.gt=n.ot=-1e10;n.active=False;n.count=0;n.prevk=None
n.fresh=lambda m:True;n.mount=S(x=0,y=0,z=0,w=1);imu=S(header=S(stamp=S(sec=0,nanosec=0)),angular_velocity=S(x=0,y=0,z=0))
def at(m,t):
    m.header.stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9));return m
lat=n.c['lat'];lon=n.c['lon'];p=projected(n.c,lat,lon,0);click=S(header=S(frame_id='map'),pose=S(pose=S(position=S(x=p.real,y=p.imag),orientation=S(x=0,y=0,z=0,w=1))))
n.initial(click)
for i in range(430):n.imu(at(imu,5+i*.005))
assert n.bias==0
gps=S(header=S(frame_id='gps_link'),gps_fix=S(fix_type=3),gnss_fix_ok=True,diff_soln=True,carr_soln=S(status=2),h_acc=15,lat=round(lat*1e7),lon=round(lon*1e7),get_fields_and_field_types=lambda:['gps_fix'])
def emit(m,p,mode):n.p=p;n.ot=stamp(m);n.mode=mode
n.emit=emit
for i in range(4):
    t=7.15+i*.2;n.imu(at(imu,t));n.gps(at(gps,t))
assert n.mode=='GPS_FIXED' and abs(n.p-p)<.02
gps.carr_soln.status=1
for i in range(4):
    t=7.95+i*.2;n.imu(at(imu,t));n.gps(at(gps,t))
assert n.mode=='GPS_FLOAT'
last=n.ot;gps.lon+=10000;n.imu(at(imu,t+.2));n.gps(at(gps,t+.2));assert n.ot==last
n.imu(at(imu,t+1));assert n.mode=='WAIT_INITIALPOSE' and not n.active
print('initial heading, bias, FIXED, FLOAT, jump rejection, IMU timeout: OK')
