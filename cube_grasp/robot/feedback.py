# SPDX-License-Identifier: MulanPSL-2.0
"""Poll arm feedback and compare FK to target; freshness is not proven by SDK."""
import time
import numpy as np
from scipy.spatial.transform import Rotation

class ArrivalUnknown(RuntimeError): pass

def wait_arrival(adapter, kin, expected_head, target, *, timeout_s, pos_tol_m, clock=time.monotonic, wall=time.time, head_age_s=2., sleep=time.sleep, cancelled=lambda:False):
    head=np.asarray(expected_head,float); goal=np.asarray(target,float)
    if head.shape!=(2,) or goal.shape!=(4,4) or not np.isfinite(head).all() or not np.isfinite(goal).all(): raise ValueError('invalid target')
    if not np.isfinite(head_age_s) or head_age_s<=0: raise ValueError('invalid head age')
    if not np.isfinite(timeout_s) or timeout_s<=0 or not np.isfinite(pos_tol_m) or pos_tol_m<=0: raise ValueError('invalid arrival limits')
    end=clock()+timeout_s; stable=0
    try:
        while clock()<end:
            if cancelled(): raise ArrivalUnknown('cancelled')
            h=adapter.call('head_state'); a=adapter.call('arm_state')
            hp=np.asarray(h.positions,float); q=np.asarray(a.positions,float); dq=np.asarray(a.velocities,float)
            stamp=float(h.received_at_unix_s)
            if not np.isfinite(stamp) or not 0<=wall()-stamp<=head_age_s: raise ArrivalUnknown('head read expired')
            if hp.shape!=(2,) or q.shape!=(6,) or dq.shape!=(6,) or not np.isfinite(np.r_[hp,q,dq]).all(): raise ArrivalUnknown('invalid feedback')
            if np.max(np.abs(hp-head))>np.deg2rad(1.): raise ArrivalUnknown('head moved')
            actual=kin.ee_in_base(hp,q)
            if actual.shape!=(4,4) or not np.isfinite(actual).all(): raise ArrivalUnknown('invalid FK')
            position=np.linalg.norm(actual[:3,3]-goal[:3,3])
            angle=Rotation.from_matrix(actual[:3,:3]@goal[:3,:3].T).magnitude()
            if position<=pos_tol_m and angle<=np.deg2rad(3.) and np.max(np.abs(dq))<=np.deg2rad(10.):
                stable+=1
                if stable>=3: return actual
            else: stable=0
            sleep(.1)
    except ArrivalUnknown: raise
    except Exception as exc: raise ArrivalUnknown('feedback unavailable; state unknown') from exc
    raise ArrivalUnknown('arrival timeout; dispatched motion may continue')
