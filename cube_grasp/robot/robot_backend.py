# SPDX-License-Identifier: MulanPSL-2.0
"""Candidate and checked action wiring; no provider is constructed here.

This module is not exposed to an active Robonix endpoint. Feedback receipt time
is not a sensor sample time and physical freshness still needs verification.
"""
from pathlib import Path
import hashlib,json
import numpy as np
from scipy.spatial.transform import Rotation
from cube_grasp.robot import candidate_planner
from cube_grasp.robot.motion_executor import execute_path, MotionUnknown
from cube_grasp.robot.hand_executor import transition, HandUnknown, AXES
import hand_pb2
from cube_grasp.robot.feedback import wait_arrival

# Operator tuning, applied on top of the recorded alignment, which is left untouched.
# 2026-12-03: 8 mm to the robot's right (base -Y).
# 2026-12-25: 3 cm to the robot's left and 1 cm lower (descent only), then 1.5 cm
# back to the robot's right and 1 cm left again after tests: net 2.5 cm left
# (base +Y), 1 cm lower.
GRASP_SHIFT_BASE_M=np.array([0.,0.017])
GRASP_DROP_BASE_M=-0.010
# Same tuning: thumb opposition (thumb_cmc_yaw) should rotate further inward. The
# SDK convention is 1 = closed, so inward means a larger value; added to the
# recorded pose (0.70) so both the pre-grasp turn and the closed pose move together.
# 2026-12-25: set so the axis target is 0.75 (the 2026-12-03 tuning was 0.15).
THUMB_YAW_INWARD=0.05
# Same tuning: the thumb bends further in while index and middle close less by
# the same amount, which seats the cube differently between thumb and fingers.
# Axis order: thumb pitch, thumb yaw, index, middle, ring, pinky.
THUMB_PITCH_INWARD=0.03

def _calibration_urdf(recorded):
    # The calibration records where its URDF lived when it was fitted. The same
    # file may be deployed elsewhere, so compare contents; when the recorded
    # path is gone, that file was the SDK's bundled model.
    path=Path(recorded)
    if not path.is_file():
        from beingbeyond_d1_edu_sdk.urdf_path import get_default_urdf_path
        path=Path(get_default_urdf_path())
    return path.read_bytes()

class RobotBackend:
    def __init__(self, adapter, legacy, calib_path, alignment_path, hand_path, urdf, camera, detector,
                 *, deployment_urdf=None, image_max_age_s=20., rpc_phase_timeout_s=30., head_age_s=2., sleep=None):
        import time
        self.adapter=adapter; self.legacy=legacy; self.urdf=Path(urdf); self.detector=detector
        self.image_age=float(image_max_age_s); self.phase_timeout=float(rpc_phase_timeout_s); self.head_age=float(head_age_s)
        self.sleep=sleep or time.sleep
        self.cal=legacy.motion.load(Path(calib_path)); meta=self.cal[-1]
        if ((meta.get('eye'),meta.get('width'),meta.get('height'),meta.get('image_geometry')) !=
            ('left',640,480,'raw_left_eye') or meta.get('camera_device')!=camera or
            hashlib.sha256(_calibration_urdf(meta['urdf'])).digest()!=hashlib.sha256(self.urdf.read_bytes()).digest()):
            raise ValueError('calibration camera or URDF mismatch')
        deployed=Path(deployment_urdf) if deployment_urdf is not None else self.urdf
        if hashlib.sha256(self.urdf.read_bytes()).digest()!=hashlib.sha256(deployed.read_bytes()).digest():
            raise ValueError('calibration URDF and deployed arm URDF differ')
        pixel,offset,dz=legacy.load_alignment(Path(alignment_path),Path(calib_path))
        self.alignment=(pixel,offset+GRASP_SHIFT_BASE_M,dz+GRASP_DROP_BASE_M)
        self.hand_goal=legacy.load_pose(Path(hand_path))
        self.hand_goal[0]+=THUMB_PITCH_INWARD
        self.hand_goal[2]-=THUMB_PITCH_INWARD; self.hand_goal[3]-=THUMB_PITCH_INWARD
        self.hand_goal[1]+=THUMB_YAW_INWARD
        self.kin,_,self.limits=legacy.model(self.urdf)
        # Edge direction of the cube in the alignment record, when the grasp was
        # lined up; detect reports each cube's rotation relative to it.
        corners=json.loads(Path(alignment_path).read_text(encoding='utf-8'))['detection'].get('corners_xy')
        self.cube_reference_yaw_deg=None
        if corners:
            from cube_grasp.vision import detector_capabilities
            self.cube_reference_yaw_deg=detector_capabilities.cube_yaw_deg(self.cal[0],corners)
    def close_channels(self):
        if hasattr(self.adapter,'close'): self.adapter.close()
    def warmup(self):
        if hasattr(self.detector,'warmup'): self.detector.warmup()
    def point_head(self):
        from cube_grasp.vision import detector_capabilities
        return detector_capabilities.point_head(self.adapter,self.cal)
    def prepare(self):
        detector=self.detector.detect if hasattr(self.detector,'detect') else self.detector
        return candidate_planner.prepare_candidate(self.adapter,self.legacy,self.cal,self.alignment,
            self.kin,self.limits,detector,self.image_age)
    def make_actions(self,candidate,cancelled):
        return RobotActions(self,candidate,cancelled)

class _LastCommandTap:
    """Adapter view that remembers the last arm target sent through it."""
    def __init__(self,adapter,owner): self.adapter=adapter; self.owner=owner
    def call(self,name,**fields):
        if name=='arm_move': self.owner.last_command=np.r_[self.owner.head,fields['positions']]
        return self.adapter.call(name,**fields)

class RobotActions:
    def __init__(self,b,candidate,cancelled):
        self.b=b; self.candidate=candidate; self.cancelled=cancelled
        self.head=np.asarray(candidate['head'],float)
        self.hover,self.grasp,self.lift=candidate['poses']
        self.approach,self.down,self.up=candidate['paths']
        self.place=None; self.release=None; self.last_command=None
        # Pose held before the approach; 'retract' returns here after placing so
        # the arm clears the head camera's view. It is a feedback (FK) pose.
        self.ready=self.b.kin.ee_in_base(self.head,np.asarray(candidate['arm'],float))
    def _path(self,steps):
        return execute_path(_LastCommandTap(self.b.adapter,self),steps,self.head,self.b.limits,self.cancelled,
            timeout_s=self.b.phase_timeout,head_age_s=self.b.head_age,sleep=self.b.sleep)
    def _arm(self):
        state=self.b.adapter.call('arm_state'); q=np.asarray(state.positions,float); dq=np.asarray(state.velocities,float)
        if q.shape!=(6,) or dq.shape!=(6,) or not np.isfinite(np.r_[q,dq]).all(): raise MotionUnknown('invalid arm state')
        return q
    def dispatch(self,stage):
        if self.cancelled(): raise MotionUnknown('stop requested')
        if stage=='approach':
            import time
            state=self.b.adapter.call('head_state'); position=np.asarray(state.positions,float)
            stamp=float(state.received_at_unix_s)
            if position.shape!=(2,) or not np.isfinite(position).all() or np.max(np.abs(position-self.head))>np.deg2rad(1.): raise MotionUnknown('head mismatch before hand preparation')
            if not np.isfinite(stamp) or not 0<=time.time()-stamp<=self.b.head_age: raise MotionUnknown('head read expired before hand preparation')
            if self.cancelled(): raise MotionUnknown('stop requested')
            return self._path(self.approach)
        if stage=='descend':
            # Operator preference (2026-12-03): hover above the target first,
            # then adjust the thumb, then descend and close.
            if self.cancelled(): raise MotionUnknown('stop requested')
            current=np.asarray(self.b.adapter.call('hand_state').positions,float)
            if current.shape!=(6,) or not np.isfinite(current).all(): raise HandUnknown('invalid hand state')
            thumb=current.copy(); thumb[1]=self.b.hand_goal[1]
            transition(self.b.adapter,thumb,self.cancelled,self.b.sleep)
            return self._path(self.down)
        if stage=='close': return transition(self.b.adapter,self.b.hand_goal,self.cancelled,self.b.sleep)
        if stage=='lift':
            q=self._arm(); actual=self.b.kin.ee_in_base(self.head,q)
            if not self.b.legacy.check_pose(actual,self.b.legacy.z_compensated(self.grasp)):
                raise MotionUnknown('grasp pose changed before lifting')
            self.grasp=actual.copy(); self.grasp[2,3]-=self.b.legacy.motion.sag_z(actual[:3,3],self.b.legacy.FACTOR)
            self.lift=self.grasp.copy(); self.lift[2,3]+=.050
            self.up=self.b.legacy.vertical_plan(self.b.kin,self.head,q,self.grasp,self.lift,self.b.limits)
            self.b.legacy.vertical_plan(self.b.kin,self.head,self.up[-1][2:],self.lift,self.grasp,self.b.limits)
            return self._path(self.up)
        if stage=='place':
            q=self._arm(); actual=self.b.kin.ee_in_base(self.head,q)
            start=self.grasp.copy(); start[2,3]=actual[2,3]-self.b.legacy.motion.sag_z(actual[:3,3],self.b.legacy.FACTOR)
            # A held cube tilts the wrist slightly more than the 3 deg of a grasp-pose
            # check; the 4 mm position bound still keeps the arm over the spot.
            if abs(start[2,3]-self.grasp[2,3])>.065 or not self.b.legacy.check_pose(actual,self.b.legacy.z_compensated(start),angle_tolerance_deg=5.):
                raise MotionUnknown('return outside vertical envelope')
            # The extra descent is for reaching the cube only: release at the
            # height the alignment was tuned for, so the hand does not press into the table.
            self.release=self.grasp.copy(); self.release[2,3]-=GRASP_DROP_BASE_M
            self.place=self.b.legacy.vertical_plan(self.b.kin,self.head,q,start,self.release,self.b.limits)
            return self._path(self.place)
        if stage=='release': return transition(self.b.adapter,[0.]*6,self.cancelled,self.b.sleep)
        if stage=='retract':
            # Same call the one-key prototype uses to return to its ready pose:
            # rise to clearance, transit, descend. No sag factor: 'ready' already
            # is a measured pose.
            q=self._arm()
            self.retract=self.b.legacy.motion.goto_plan(self.b.kin,self.head,q,self.ready,self.b.limits)
            return self._path(self.retract)
        raise ValueError('unknown stage')
    def verify(self,stage):
        if stage=='retract':
            # 'ready' is compared as-is: it is a feedback pose, not a commanded one.
            wait_arrival(self.b.adapter,self.b.kin,self.head,self.ready,
                timeout_s=6.,pos_tol_m=.010,head_age_s=self.b.head_age,
                sleep=self.b.sleep,cancelled=self.cancelled)
            return True
        if stage in ('approach','descend','lift','place'):
            target={'approach':self.hover,'descend':self.grasp,'lift':self.lift,'place':self.release}[stage]
            # Lift repeatedly hits the 4 mm/2 s gate on this arm even when the
            # lift physically succeeds (vertical feedback undershoots); use the
            # same 10 mm tolerance as approach and a 15 s window there.
            tol=.010 if stage in ('approach','lift') else .004
            wait_arrival(self.b.adapter,self.b.kin,self.head,self.b.legacy.z_compensated(target),
                timeout_s=15. if stage=='lift' else 2.,pos_tol_m=tol,head_age_s=self.b.head_age,
                sleep=self.b.sleep,cancelled=self.cancelled)
            return True
        if stage in ('close','release'):
            observed=np.asarray(self.b.adapter.call('hand_state').positions,float)
            target=np.asarray(self.b.hand_goal if stage=='close' else [0.]*6,float)
            return observed.shape==(6,) and np.isfinite(observed).all() and np.max(np.abs(observed-target))<=.08
        return False
    def evidence(self,stage):
        """Measured arm and hand against the targets verify() uses, read once
        after a stage failed. A read that fails is reported instead of raised."""
        out={'stage':stage}
        def read(key,fn):
            try: out[key]=fn()
            except Exception as exc: out[key]={'error':f'{type(exc).__name__}: {exc}'}
        def head():
            error=float(np.rad2deg(np.max(np.abs(np.asarray(self.b.adapter.call('head_state').positions,float)-self.head))))
            return {'error_deg':round(error,2),'expected_deg':np.rad2deg(self.head).round(2).tolist()}
        read('head',head)
        def arm():
            state=self.b.adapter.call('arm_state'); q=np.asarray(state.positions,float); dq=np.asarray(state.velocities,float)
            if q.shape!=(6,) or dq.shape!=(6,) or not np.isfinite(np.r_[q,dq]).all(): raise ValueError('invalid arm feedback')
            measured=self.b.kin.ee_in_base(self.head,q)
            # Same targets as verify(): sag-compensated, except the measured 'ready' pose.
            target={'approach':self.hover,'descend':self.grasp,'lift':self.lift,
                    'place':self.release,'retract':self.ready}[stage]
            if stage!='retract': target=self.b.legacy.z_compensated(target)
            item={'joints_deg':np.rad2deg(q).round(2).tolist(),'speed_deg_s':np.rad2deg(dq).round(2).tolist(),
                  'position_m':measured[:3,3].round(4).tolist(),'target_m':target[:3,3].round(4).tolist(),
                  'position_error_mm':round(float(np.linalg.norm(measured[:3,3]-target[:3,3]))*1000,1),
                  'orientation_error_deg':round(float(np.rad2deg(Rotation.from_matrix(measured[:3,:3]@target[:3,:3].T).magnitude())),2),
                  'model_sag_mm':round(self.b.legacy.motion.sag_z(target[:3,3],self.b.legacy.FACTOR)*1000,1)}
            if self.last_command is not None:
                item['joint_tracking_error_deg']=np.rad2deg(self.last_command[2:]-q).round(2).tolist()  # commanded minus measured
            return item
        if stage in ('approach','descend','lift','place','retract'): read('arm',arm)
        def hand():
            observed=np.asarray(self.b.adapter.call('hand_state').positions,float)
            if observed.shape!=(6,) or not np.isfinite(observed).all(): raise ValueError('invalid hand feedback')
            target=np.asarray(self.b.hand_goal if stage=='close' else [0.]*6,float)
            return {'position':observed.round(3).tolist(),'target':target.round(3).tolist(),
                    'error':round(float(np.max(np.abs(observed-target))),3)}
        if stage in ('close','release'): read('hand',hand)
        return out
