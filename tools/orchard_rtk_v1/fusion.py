"""Planar local odometry. Inputs/outputs use SI units and acquisition time."""
from math import *
from collections import deque

def rot(p,a): return p*complex(cos(a),sin(a))
def angle(z): return atan2(z.imag,z.real)
def wrap(a): return atan2(sin(a),cos(a))

class Fusion:
    def __init__(self,arm=-.45+0j, *, fixed_only=False):
        self.fixed_only=fixed_only
        self.last_sample=-inf
        self.corrected=False
        self.arm=arm; self.p=0j; self.y=None; self.it=self.vt=self.gt=self.ot=-1e20
        self.v=None; self.g=None; self.origin=None; self.align=None; self.pairs=deque(maxlen=120)
        self.legs=deque(maxlen=10); self.axis=None; self.w=0.; self.lastyaw=None; self.last_g_mode=0; self.streak=0
        self.mode='WAIT'; self.fixed_t=-1e20; self.goodvo=False; self.lastemit=None; self.twist=0j
    def imu(self,t,w):
        if not isfinite(w) or abs(w)>2 or t<=self.it:return
        if self.y is not None and t-self.it<.15:self.y=wrap(self.y+w*(t-self.it))
        self.it=t;self.w=w
    def lost(self,t):
        if t>=self.vt:self.goodvo=False;self.v=None;self.pairs.clear()
    def emit(self,t,mode):
        if t<=self.ot or abs(self.it-t)>.35:return
        if self.lastemit is not None:
            dt=t-self.ot
            if dt<.035:return
            inst=rot((self.p-self.lastemit)/dt,-self.y)
            self.twist=.7*self.twist+.3*inst if dt<.8 else 0j
        self.ot=t;self.mode=mode;self.lastemit=self.p
        return (t,self.p,self.y,self.twist,self.w,mode)
    def vo(self,t,p,y):
        if t<=self.vt or not all(map(isfinite,(p.real,p.imag,y))) or abs(t-self.it)>.35:return
        dt=t-self.vt
        if self.y is None:self.y=y;self.p=p
        ok=self.v is not None and dt<.65 and abs(p-self.v)<=.05+.5*dt and abs(wrap(y-self.lastyaw))<.10+dt
        if ok:
            self.p+=rot(p-self.v,self.y-self.lastyaw)
            self.y=wrap(self.y+.15*wrap(y-self.y)) if abs(wrap(y-self.y))<.35 else self.y
        else:self.pairs.clear()
        self.v=p;self.lastyaw=y;self.vt=t;self.goodvo=ok
        if not ok:return
        if not self.fixed_only and self.align is not None and t-self.fixed_t<.35:return
        if self.fixed_only and self.corrected:
            self.corrected=False
            return self.emit(t,'RGBD_FIXED')
        return self.emit(t,'RGBD' if self.align is not None else 'RGBD_ALIGNING')
    def gps(self,t,lat,lon,quality,h,valid):
        if self.fixed_only:
            # Reject before setting the origin, learning alignment or updating pose.
            if not isfinite(t) or t<=self.last_sample:return
            self.last_sample=t
            if (quality!=2 or not valid or not .001<=h<=.12
                    or not (-90<lat<90 and -180<lon<180)
                    or self.y is None or abs(t-self.it)>.35):
                self.corrected=False
                self.streak=0
                self.pairs.clear()
                return
        if self.y is None or abs(t-self.it)>.35 or not valid or quality not in (1,2) or not (.001<=h<=(.12 if quality==2 else .18)) or not(-90<lat<90 and -180<lon<180):return
        if self.origin is None:self.origin=(lat,lon)
        a,b=self.origin
        g=complex((lon-b)*111320*cos(radians(a)),(lat-a)*111320)
        dt=t-self.gt
        if dt<=0:return
        if self.g is not None and abs(g-self.g)>.12+.45*min(dt,2.):return
        self.streak=self.streak+1 if dt<.6 and self.last_g_mode==quality else 1
        self.g=g;self.gt=t;self.last_g_mode=quality
        vo=self.goodvo and abs(self.vt-t)<.45
        if self.align is None and vo and abs(self.vt-t)<.28:
            ant=self.p+rot(self.arm,self.y);self.pairs.append((t,g,ant))
            while self.pairs and t-self.pairs[0][0]>23:self.pairs.popleft()
            if len(self.pairs)>=12:
                t0,g0,p0=self.pairs[0]; dg=g-g0; dp=ant-p0
                # Combine nonoverlapping, internally continuous legs. Never fit across lost frames.
                if min(abs(dg),abs(dp))>=.38:
                    if .77<abs(dp)/abs(dg)<1.3:
                        rr=rot(1,angle(dp)-angle(dg))
                        if max(abs(rr*(x-g0)-(y-p0)) for _,x,y in self.pairs)<.12:
                            self.legs.append((t,rr,min(abs(dp),abs(dg))))
                    self.pairs.clear();self.pairs.append((t,g,ant))
                    while self.legs and t-self.legs[0][0]>90:self.legs.popleft()
                    if sum(k[2] for k in self.legs)>=1.0 and len(self.legs)>=2:
                        mean=sum(r*w for _,r,w in self.legs)
                        if abs(mean)>0:
                            R=mean/abs(mean)
                            if all(abs(angle(r/R))<radians(10) for _,r,w in self.legs):
                                self.align=(R,ant-R*g)
        if self.align is None or self.streak<3:return
        R,shift=self.align; target=R*g+shift-rot(self.arm,self.y)
        err=target-self.p
        if abs(err)>.30:return
        if self.fixed_only:
            # Correct the next RGB-D pose; never create a GPS-only odometry stream.
            if vo:
                correction=err*.75
                self.p+=correction
                # Do not interpret GPS corrections as wheel velocity.
                if self.lastemit is not None:self.lastemit+=correction
                self.corrected=True
                self.fixed_t=t
            return
        if quality==1 and vo:return
        if quality==2:self.fixed_t=t
        self.p+=err*(.75 if quality==2 else .50)
        return self.emit(t,'FIXED_IMU' if quality==2 else 'FLOAT_IMU')
