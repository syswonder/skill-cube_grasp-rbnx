# SPDX-License-Identifier: MulanPSL-2.0
"""Checked path dispatch building block. Not wired to the live skill gate."""
import math
import time
import numpy as np

class MotionUnknown(RuntimeError): pass

# Joint-space pace of the dispatched stream. Kept below the arm profile (35 deg/s,
# 35 deg/s^2) so the controller tracks a moving target
# instead of restarting a small goal at every waypoint.
PATH_PACE_RAD_S=0.35  # 20 deg/s
MIN_STEP_INTERVAL_S=0.08
LAG_LIMIT_RAD=np.deg2rad(10.)
LAG_WAIT_S=3.        # longest the stream may hold for the arm to get back within the lag limit
LAG_POLL_S=0.05

def step_intervals(path):
    """Nominal seconds to wait before each waypoint, from the planned joint steps.

    The first waypoint is due immediately; later ones follow at pace, floored
    by MIN_STEP_INTERVAL_S.
    """
    path=np.asarray(path,float)
    if path.ndim!=2 or len(path)==0: raise ValueError('invalid path structure')
    if len(path)==1: return np.zeros(1)
    steps=np.abs(np.diff(path[:,2:],axis=0)).max(axis=1)
    return np.r_[0.,np.maximum(MIN_STEP_INTERVAL_S,steps/PATH_PACE_RAD_S)]

def execute_path(adapter, commands, head, limits, cancelled, *, timeout_s, head_age_s, clock=time.monotonic, wall=time.time, sleep=time.sleep):
    """Send already planned eight-joint steps via the six-axis arm RPC.

    Waypoints go out on an absolute schedule: RPC time counts toward the next
    due time and is never added to it, so transport jitter does not stretch
    the stream. A waypoint is only sent when it is within the 10 degree
    tracking-lag limit of the measured position; if the arm is further behind,
    the stream holds (for at most LAG_WAIT_S) until it catches up.

    Error means motion state unknown; no automatic home, release, or retry.
    Receipt timestamps cannot prove that SDK feedback is fresh.
    """
    head=np.asarray(head,float); limits=np.asarray(limits,float); path=np.asarray(commands,float)
    if head.shape!=(2,) or limits.shape!=(8,2) or path.ndim!=2 or path.shape[1]!=8 or len(path)==0:
        raise ValueError('invalid path structure')
    if not np.isfinite(head).all() or not np.isfinite(limits).all() or not np.isfinite(path).all(): raise ValueError('nonfinite path')
    if np.any(limits[:,0]>limits[:,1]) or np.any(path<limits[:,0]) or np.any(path>limits[:,1]): raise ValueError('path outside limits')
    if np.max(np.abs(path[:,:2]-head))>np.deg2rad(1.): raise ValueError('path head mismatch')
    if len(path)>1 and np.any(np.abs(np.diff(path[:,2:],axis=0))>np.deg2rad(10.)): raise ValueError('path joint jump')
    if not math.isfinite(timeout_s) or timeout_s<=0 or not math.isfinite(head_age_s) or head_age_s<=0: raise ValueError('invalid timeout')
    schedule=np.cumsum(step_intervals(path))

    def read_head():
        h=adapter.call('head_state'); actual=np.asarray(h.positions,float)
        if actual.shape!=(2,) or not np.isfinite(actual).all() or np.max(np.abs(actual-head))>np.deg2rad(1.): raise MotionUnknown('head mismatch')
        stamp=float(h.received_at_unix_s)
        if not math.isfinite(stamp) or not 0<=wall()-stamp<=head_age_s: raise MotionUnknown('head read expired')

    def read_arm():
        q=adapter.call('arm_state'); pos=np.asarray(q.positions,float); vel=np.asarray(q.velocities,float)
        if pos.shape!=(6,) or vel.shape!=(6,) or not np.isfinite(np.r_[pos,vel]).all(): raise MotionUnknown('invalid arm feedback')
        return pos

    start=clock(); deadline=start+timeout_s
    try:
        for index,cmd in enumerate(path):
            if cancelled(): raise MotionUnknown('cancel requested; dispatched motion may continue')
            if clock()>=deadline: raise MotionUnknown('path deadline exceeded')
            read_head(); pos=read_arm()
            # A run of large steps (far targets) can leave the arm behind, since it is
            # acceleration-limited. Hold the stream until it is back within the lag
            # limit instead of aborting; the arm keeps moving toward the last target.
            lag=np.max(np.abs(cmd[2:]-pos)); lag_deadline=min(deadline,clock()+LAG_WAIT_S)
            while lag>LAG_LIMIT_RAD:
                if cancelled(): raise MotionUnknown('cancel requested; dispatched motion may continue')
                if clock()>=lag_deadline:
                    raise MotionUnknown('path deadline exceeded' if lag_deadline==deadline else 'tracking lag exceeds 10 degrees')
                read_head(); pos=read_arm()
                lag=np.max(np.abs(cmd[2:]-pos))
                if lag>LAG_LIMIT_RAD: sleep(LAG_POLL_S)
            adapter.call('arm_move',positions=cmd[2:].tolist())
            if index+1<len(schedule):
                sleep(max(0.,start+schedule[index+1]-clock()))
    except MotionUnknown: raise
    except Exception as exc: raise MotionUnknown('RPC or feedback failure; motion state unknown') from exc
    return 'sent_not_arrived'
