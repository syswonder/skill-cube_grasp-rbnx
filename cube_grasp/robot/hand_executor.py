# SPDX-License-Identifier: MulanPSL-2.0
"""Hand command building block; not wired to a live skill."""
import math
import numpy as np
import hand_pb2

AXES=('thumb_cmc_pitch','thumb_cmc_yaw','index_mcp_pitch','middle_mcp_pitch','ring_mcp_pitch','pinky_mcp_pitch')
class HandUnknown(RuntimeError): pass

# The hand interpolates to a target on its own at the speed limit (measured
# 2026-12-03: about 0.29/s thumb yaw and 0.22/s index at 0.25), so one goal is sent
# instead of stepping 0.02 every 0.15 s, which moved in visible increments.
HAND_SPEED=0.20
GOAL_TOL=0.08      # same tolerance the stage verification applies
POLL_S=0.05
MAX_POLLS=160      # 8 s; at HAND_SPEED 0.20 the slowest measured axis needs about 5.6 s for a full stroke
STALL_POLLS=12     # 0.6 s without progress while still short of the goal
PROGRESS=0.004

def _positions(adapter):
    value=np.asarray(adapter.call('hand_state').positions,float)
    if value.shape!=(6,) or not np.isfinite(value).all() or np.any((value<0)|(value>1)): raise HandUnknown('invalid hand feedback')
    return value

def transition(adapter, target, cancelled, sleep, *, speed=HAND_SPEED):
    """Send the goal once at a limited speed, then wait until the hand is within GOAL_TOL of it.

    Feedback can be cached and is not proof of contact or of a held object.
    """
    goal=np.asarray(target,float)
    if goal.shape!=(6,) or not np.isfinite(goal).all() or np.any((goal<0)|(goal>1)):
        raise ValueError('invalid hand goal')
    if not math.isfinite(speed) or not 0<speed<=1: raise ValueError('invalid hand speed')
    try:
        if cancelled(): raise HandUnknown('cancelled; hand state unknown')
        _positions(adapter)
        adapter.call('hand_speed',limits=[hand_pb2.JointValue(name=n,value=float(speed)) for n in AXES])
        adapter.call('hand_move',targets=[hand_pb2.JointValue(name=n,value=float(v)) for n,v in zip(AXES,goal)])
        reference=None; quiet=0
        for _ in range(MAX_POLLS):
            if cancelled(): raise HandUnknown('cancelled; goal already dispatched, hand may continue')
            observed=_positions(adapter)
            if np.max(np.abs(observed-goal))<=GOAL_TOL: return 'sent_not_verified'
            quiet=0 if reference is None or np.max(np.abs(observed-reference))>PROGRESS else quiet+1
            reference=observed
            if quiet>=STALL_POLLS: raise HandUnknown('hand stalled short of goal')
            sleep(POLL_S)
        raise HandUnknown('hand did not reach goal in time')
    except HandUnknown: raise
    except Exception as exc: raise HandUnknown('hand communication failed; state unknown') from exc
