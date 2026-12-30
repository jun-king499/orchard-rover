import math
import numpy as np

def assess(fix, status, now, max_age=1.5, max_dt=0.3, max_h=0.20, max_v=0.50):
    stamp=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    if status is None: return 'WAIT_STATUS'
    if any(not 0 < stamp(m) or not -0.1 <= now-stamp(m) <= max_age for m in (fix,status)):
        return 'STALE_OR_FUTURE'
    if abs(stamp(fix)-stamp(status)) > max_dt: return 'TIME_MISMATCH'
    if fix.status.status < 0: return 'NO_FIX'
    if not (status.gps_fix_ok and status.gps_fix.fix_type==3 and
            status.diff_soln and status.carr_soln_valid and status.carr_soln.status==2):
        return 'NOT_RTK_FIXED'
    if not all(math.isfinite(v) for v in (fix.latitude,fix.longitude,fix.altitude)):
        return 'INVALID_COORDINATES'
    if not (-90<=fix.latitude<=90 and -180<=fix.longitude<=180): return 'INVALID_COORDINATES'
    if fix.position_covariance_type == 0: return 'UNKNOWN_COVARIANCE'
    c=np.array(fix.position_covariance).reshape(3,3)
    if not np.isfinite(c).all() or not np.allclose(c,c.T,atol=1e-8): return 'INVALID_COVARIANCE'
    if min(np.diag(c))<=0 or min(np.linalg.eigvalsh(c)) < -1e-9: return 'INVALID_COVARIANCE'
    h=math.sqrt(max(np.linalg.eigvalsh(c[:2,:2])))
    if h>max_h or math.sqrt(c[2,2])>max_v: return 'LOW_ACCURACY'
    return 'ACCEPT'
