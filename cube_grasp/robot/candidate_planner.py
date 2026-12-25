# SPDX-License-Identifier: MulanPSL-2.0
"""Candidate generation with injected RPC and detector; does not issue motion commands."""
import time
import numpy as np

class CandidateError(ValueError): pass

def _state(reply, n, label):
    pos=np.asarray(reply.positions,dtype=float); vel=np.asarray(reply.velocities,dtype=float)
    if pos.shape!=(n,) or vel.shape!=(n,) or not np.isfinite(np.r_[pos,vel]).all():
        raise CandidateError('invalid '+label+' feedback')
    return pos,vel

def _head(reply, wanted, now, max_age):
    pos,_=_state(reply,2,'head')
    stamp=float(reply.received_at_unix_s)
    if not np.isfinite(stamp) or not 0<=now-stamp<=max_age: raise CandidateError('head read too old')
    if np.max(np.abs(pos-wanted))>np.deg2rad(1.): raise CandidateError('head outside calibration view')
    return pos

def prepare_candidate(adapter, legacy, calibration, alignment, kin, limits, detector, max_age_s, clock=time.time):
    """Read RPC state, detect one cube and plan legacy cycle; caller controls invocation.

    Timestamps indicate receipt, not sensor freshness. No actuation methods are called.
    """
    age=float(max_age_s)
    if not np.isfinite(age) or age<=0: raise CandidateError('invalid age limit')
    expected=np.asarray(calibration[-1]['head_rad'],dtype=float)
    if expected.shape!=(2,) or not np.isfinite(expected).all(): raise CandidateError('invalid saved head')
    head=_head(adapter.call('head_state'),expected,clock(),age)
    q,_=_state(adapter.call('arm_state'),6,'arm')
    snap=adapter.call('snapshot').image
    if (snap.width,snap.height,snap.encoding)!=(640,480,'jpeg'): raise CandidateError('invalid image format')
    stamp=float(snap.header.stamp.sec)+float(snap.header.stamp.nanosec)*1e-9
    if not np.isfinite(stamp) or not 0<=clock()-stamp<=age: raise CandidateError('image too old')
    detections=detector(bytes(snap.data))
    reds=[d for d in detections if d.get('class_name')=='red_cube']
    if len(reds)!=1: raise CandidateError('expected exactly one cube')
    pixel=np.asarray(reds[0]['center_xy'],dtype=float)
    if pixel.shape!=(2,) or not np.isfinite(pixel).all() or not(0<=pixel[0]<640 and 0<=pixel[1]<480): raise CandidateError('invalid detection center')
    current=_head(adapter.call('head_state'),expected,clock(),age)
    if np.max(np.abs(current-head))>np.deg2rad(1.): raise CandidateError('head moved while detecting')
    q2,_=_state(adapter.call('arm_state'),6,'arm')
    if np.max(np.abs(q2-q))>np.deg2rad(1.): raise CandidateError('arm moved while detecting')
    if not 0<=clock()-stamp<=age: raise CandidateError('detection expired')
    poses,paths=legacy.plan_cycle(kin,current,q2,limits,calibration,pixel,alignment)
    if not 0<=clock()-stamp<=age: raise CandidateError('detection expired during planning')
    return {'pixel':pixel,'poses':poses,'paths':paths,'frame_time':stamp,'head':current,'arm':q2}
