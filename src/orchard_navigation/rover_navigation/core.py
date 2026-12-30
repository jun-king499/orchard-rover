"""Pure kinematics and stop logic; independently testable without ROS."""
import math


def ackermann(v, w, track, wheelbase, radius, steer_limit, max_rpm, max_speed, min_radius):
    if not all(math.isfinite(x) for x in (v,w,track,wheelbase,radius,steer_limit,max_rpm,max_speed,min_radius)):
        raise ValueError('nonfinite command or geometry')
    if min(track,wheelbase,radius,max_rpm,max_speed,min_radius)<=0 or not 0<steer_limit<89:
        raise ValueError('invalid geometry')
    # Nav2 profile is forward only; suppress pivot and reverse commands.
    v=max(0.0,min(v,max_speed))
    if v<0.002:
        return [0.0]*6,[0.0]*4
    r_min=max(min_radius,track/2+wheelbase/2/math.tan(math.radians(steer_limit)))
    w=max(-v/r_min,min(w,v/r_min))
    wheels=[(wheelbase/2,track/2),(wheelbase/2,-track/2),
            (0,track/2),(0,-track/2),(-wheelbase/2,track/2),(-wheelbase/2,-track/2)]
    rpms=[];angles=[]
    for x,y in wheels:
        vx,vy=v-w*y,w*x
        a=math.atan2(vy,vx)
        angles.append(math.degrees(a))
        rpms.append(math.hypot(vx,vy)*60/(2*math.pi*radius))
    scale=min(1.0,max_rpm/max(max(rpms),1e-9))
    return [r*scale for r in rpms],[angles[i] for i in (0,1,4,5)]


def parse_telemetry(line):
    tok=line.split()
    if not tok or tok[0]!='T':
        return None
    try:
        vi,si,ei=tok.index('V'),tok.index('S'),tok.index('E')
        rpm=[float(v) for v in tok[vi+1:si]]
        deg=[float(v) for v in tok[si+1:ei]]
        enabled=int(tok[ei+1])
        if len(rpm)!=6 or len(deg)!=4 or enabled not in (0,1):
            return None
        if not all(math.isfinite(v) for v in rpm+deg):
            return None
        return rpm,deg,enabled
    except (ValueError,IndexError):
        return None


class Watchdog:
    def __init__(self,command_timeout=0.5):
        self.timeout=command_timeout
        self.armed=False
        self.command_time=None
        self.used_command=False
    def arm(self,enabled,healthy):
        self.armed=bool(enabled and healthy)
        self.used_command=False
        self.command_time=None  # no pre-arm command may move the rover
        return self.armed
    def command(self,now):
        self.command_time=now
    def step(self,now,healthy):
        if not healthy:
            self.armed=False
        fresh=self.command_time is not None and 0<=now-self.command_time<=self.timeout
        if self.armed and fresh:
            self.used_command=True
            return True
        if self.armed and self.used_command and not fresh:
            self.armed=False  # explicit re-arm required after command loss
        return False
