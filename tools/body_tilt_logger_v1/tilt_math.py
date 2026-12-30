import math

def matrix(q):
    x, y, z, w = q
    n = math.sqrt(sum(v*v for v in q))
    if not math.isfinite(n) or n < 1e-8:
        raise ValueError('invalid quaternion')
    x,y,z,w = [v/n for v in q]
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]

def body_angles(world_imu, base_imu):
    a,b = matrix(world_imu),matrix(base_imu)
    r = [[sum(a[i][k]*b[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    roll = math.atan2(r[2][1],r[2][2])
    pitch = math.atan2(-r[2][0],math.hypot(r[2][1],r[2][2]))
    tilt = math.acos(max(-1,min(1,r[2][2])))
    return tuple(math.degrees(v) for v in (roll,pitch,tilt))

def difference(a,b):
    return (a-b+180)%360-180

def mean_angle(values):
    return math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in values),sum(math.cos(math.radians(v)) for v in values)))
