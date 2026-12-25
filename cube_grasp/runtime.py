# SPDX-License-Identifier: MulanPSL-2.0
"""Stateful task coordinator. Does not construct an RPC client or start hardware."""
from dataclasses import asdict
import secrets
import threading
import time
from cube_grasp.cycle_controller import Cycle
from cube_grasp.auto_actions import AutoRunner, PICK_STAGES, PLACE_STAGES

class Runtime:
    """One task; lock stays held after an unknown outcome until manual disposal.

    The backend must implement prepare(), make_actions(candidate, cancelled),
    and provide actual verification. Human approvals need a trusted external
    channel; a boolean supplied by a model is not proof of human consent.
    Automatic pick/place runs the same checked stages without terminal approval;
    'complete_unverified' still means grasp and release are unproven.
    """
    def __init__(self, backend, device_lock, *, clock=time.monotonic, ttl_s=20.):
        self.backend=backend; self.device_lock=device_lock; self.clock=clock; self.ttl=float(ttl_s)
        if not 0 < self.ttl <= 20: raise ValueError('invalid confirmation window')
        self._mutex=threading.Lock(); self.cycle=None; self.task_id=None; self.token=None
        self._used=set(); self._lock_held=False; self._working=False
        self._auto=None; self._auto_actions=None
    def warmup(self):
        with self._mutex:
            if self.task_id is not None: raise RuntimeError('task active')
            self.backend.warmup()
            return {'stage':'ready','status':'detector_ready'}
    def prepare(self, task_id):
        with self._mutex:
            if not isinstance(task_id,str) or not task_id.strip(): raise ValueError('task_id required')
            if self.task_id is not None or self._auto is not None or task_id in self._used: raise ValueError('task active or task_id reused')
            self.device_lock.acquire(); self._lock_held=True
            self._used.add(task_id); self.task_id=task_id
            try:
                started=self.clock(); candidate=self.backend.prepare()
                remaining=self.ttl-(self.clock()-started)
                if remaining<=0: raise RuntimeError('candidate expired during preparation')
                token=secrets.token_urlsafe(24); self.token=token
                # Cancellation is wired before any step is allowed.
                proxy=threading.Event()
                actions=self.backend.make_actions(candidate,proxy.is_set)
                self.cycle=Cycle(actions,clock=self.clock)
                self.cycle.cancel_event=proxy
                self.cycle.begin(token,self.clock()+remaining)
                preview={}
                if isinstance(candidate,dict) and 'pixel' in candidate and 'poses' in candidate:
                    preview={'pixel_xy':candidate['pixel'].tolist(),
                             'hover_xyz_m':candidate['poses'][0][:3,3].tolist(),
                             'grasp_xyz_m':candidate['poses'][1][:3,3].tolist(),
                             'lift_xyz_m':candidate['poses'][2][:3,3].tolist(),
                             'frame_time_unix_s':candidate['frame_time'],
                             'warning':'geometry candidate only; no collision or grasp verification'}
                return {'task_id':task_id,'candidate_id':token,'stage':'confirm','status':'awaiting_confirmation','preview':preview}
            except Exception:
                # prepare() is read-only; release the lock and reject reuse of the ID.
                try:
                    if hasattr(self.backend,'close_channels'): self.backend.close_channels()
                finally:
                    self.device_lock.release(); self._lock_held=False
                    self.task_id=None; self.token=None; self.cycle=None
                raise
    def confirm(self, task_id, token):
        with self._mutex:
            self._require(task_id)
            return asdict(self.cycle.confirm(token))
    def step(self, task_id, stage, *, operator_confirmed=False):
        with self._mutex:
            self._require(task_id)
            if self._working: raise RuntimeError('another stage is running')
            self._working=True; cycle=self.cycle
        try:
            return asdict(cycle.step(stage,confirmed=operator_confirmed))
        finally:
            with self._mutex: self._working=False
    def finish(self, task_id, *, operator_confirmed=False):
        with self._mutex:
            self._require(task_id)
            if self._working: raise RuntimeError('a stage is still running')
            if operator_confirmed is not True: raise ValueError('manual workspace check required')
            if self.cycle.stage not in ('done','blocked'): raise RuntimeError('task is not terminal')
            if hasattr(self.backend,'close_channels'): self.backend.close_channels()
            self.device_lock.release(); self._lock_held=False
            result={'task_id':task_id,'stage':self.cycle.stage,'status':'released_after_operator_check'}
            self.task_id=None; self.cycle=None; self.token=None
            return result
    def request_stop(self, task_id):
        # Deliberately avoid the runtime and cycle locks: this must work while
        # a step is blocked inside an RPC. Already-dispatched motion can continue.
        session=self._auto
        if task_id!=self.task_id or self.cycle is None:
            if session is None or task_id!=session['task_id']: raise ValueError('unknown task')
            session['runner'].request_stop()
            return {'task_id':task_id,'status':'stop_requested_motion_may_continue'}
        cycle=self.cycle
        cycle.request_stop()
        if not self._working:
            with self._mutex:
                if not self._working and self.cycle is cycle and cycle.stage not in ('done','blocked'):
                    cycle.stop()
        return {'task_id':task_id,'status':'stop_requested_motion_may_continue'}
    def status(self, task_id):
        self._require(task_id)
        return asdict(self.cycle.snapshot())
    def _require(self, task_id):
        if task_id!=self.task_id or self.cycle is None: raise ValueError('unknown task')
    # ── Automatic (approval-free) pick/place; same checked actions, no gates ──
    def auto_pick(self, task_id):
        return self._auto_run(task_id, PICK_STAGES)
    def auto_place(self, task_id):
        return self._auto_run(task_id, PLACE_STAGES)
    def auto_grasp(self, task_id):
        """One call for chat: pick the cube, then put it back where it was.
        A pick that ends blocked is returned as is; nothing further is dispatched."""
        picked=self._auto_run(task_id, PICK_STAGES)
        if picked['stage']!='done': return picked
        result=self._auto_run(picked['task_id'], PLACE_STAGES)
        # The place runner starts from 'no'; after a whole grasp nothing about holding is proven.
        result['holding']='unknown'
        result['reason']='picked and put back at the pick position; each stage dispatched and arrival-checked; grasp, holding and release are unverified'
        return result
    @staticmethod
    def _candidate_preview(candidate):
        if isinstance(candidate,dict) and 'pixel' in candidate and 'poses' in candidate:
            return {'pixel_xy':candidate['pixel'].tolist(),
                    'hover_xyz_m':candidate['poses'][0][:3,3].tolist(),
                    'grasp_xyz_m':candidate['poses'][1][:3,3].tolist(),
                    'lift_xyz_m':candidate['poses'][2][:3,3].tolist(),
                    'frame_time_unix_s':candidate['frame_time'],
                    'warning':'geometry candidate only; no collision or grasp verification'}
        return {}
    def _auto_run(self, task_id, stages):
        placing=stages[0]=='place'
        with self._mutex:
            # A pick may leave the id empty: one is generated and returned, so a
            # chat caller never has to invent a unique id.
            if not placing and (task_id is None or not str(task_id).strip()):
                task_id='auto-'+secrets.token_hex(4)
            if not isinstance(task_id,str) or not task_id.strip(): raise ValueError('task_id required')
            session=self._auto
            # place continues the pick session, so reusing the pick's task_id
            # is expected; any other reuse is rejected.
            continuing_place=placing and session is not None and task_id==session['task_id']
            if task_id in self._used and not continuing_place: raise ValueError('task_id reused')
            if self.task_id is not None: raise ValueError('staged task active')
            if self._working: raise RuntimeError('another stage is running')
            # Call-level device lock: every motion call acquires it at entry and
            # releases it when the call ends — done OR blocked. The lock is never
            # held between calls.
            if placing:
                if session is None or session['runner'].stage!='done' or session['stages'][0]!='approach':
                    raise RuntimeError('place needs a completed automatic pick session')
                preview=session['preview']
                self.device_lock.acquire(); self._lock_held=True
                runner=AutoRunner(); runner.bind(session['actions'])
                session={'task_id':task_id,'runner':runner,'stages':stages,'actions':session['actions'],'preview':preview}
                self._auto=session
                self._used.add(task_id)
            else:
                if session is not None:
                    # A completed pick session waits for place_cube; a new pick
                    # supersedes it (the caller decided not to place). Note the
                    # hand may still hold the previous cube physically.
                    self._auto=None; self._auto_actions=None
                preview={}
                self.device_lock.acquire(); self._lock_held=True
                runner=AutoRunner()
                # Session is registered before prepare() so request_stop works
                # while detection/planning is still running.
                session={'task_id':task_id,'runner':runner,'stages':stages,'actions':None,'preview':{}}
                self._auto=session
                # Burn the id before prepare: a failed prepare must not leave
                # the same id silently reusable.
                self._used.add(task_id)
                try:
                    self.backend.warmup()
                    # Right after a start the head is at home; turn it to the
                    # calibration view so a chat grasp does not depend on a
                    # detect having been called first.
                    self.backend.point_head()
                    candidate=self.backend.prepare()
                except Exception:
                    if hasattr(self.backend,'close_channels'): self.backend.close_channels()
                    self.device_lock.release(); self._lock_held=False
                    self._auto=None
                    raise
                actions=self.backend.make_actions(candidate,runner.cancel_event.is_set)
                runner.bind(actions)
                preview=self._candidate_preview(candidate)
                session['actions']=actions; session['preview']=preview
            self._used.add(task_id)
            self._working=True
        try:
            result=runner.run(stages,task_id)
        except BaseException:
            with self._mutex:
                if self._lock_held:
                    if hasattr(self.backend,'close_channels'): self.backend.close_channels()
                    self.device_lock.release(); self._lock_held=False
                    self._auto=None; self._auto_actions=None
            raise
        finally:
            with self._mutex: self._working=False
        with self._mutex:
            # Done or blocked, this call releases the device. A completed pick
            # keeps its session (actions + preview) so place_cube can continue;
            # the lock itself is re-acquired by the place call.
            if runner.stage=='done' and not placing:
                self._auto_actions=session['actions']
                if self._lock_held:
                    self.device_lock.release(); self._lock_held=False
            else:
                if hasattr(self.backend,'close_channels'): self.backend.close_channels()
                self.device_lock.release(); self._lock_held=False
                self._auto=None; self._auto_actions=None
        result=dict(result); result['preview']=dict(preview); result['preview']['holding']=result['holding']
        return result
    def auto_status(self, task_id):
        with self._mutex:
            session=self._auto
            if session is None or task_id!=session['task_id']: raise ValueError('unknown task')
            return session['runner'].snapshot()
    def auto_finish(self, task_id, *, operator_confirmed=False):
        with self._mutex:
            session=self._auto
            if session is None or task_id!=session['task_id']: raise ValueError('unknown task')
            if self._working: raise RuntimeError('a stage is still running')
            if session['runner'].stage!='done': raise RuntimeError('blocked session needs manual recovery, not finish')
            if operator_confirmed is not True: raise ValueError('manual workspace check required')
            # Call-level lock: a completed pick already released it; release only
            # what this process still holds (e.g. a staged-style session).
            if self._lock_held:
                if hasattr(self.backend,'close_channels'): self.backend.close_channels()
                self.device_lock.release(); self._lock_held=False
            self._auto=None; self._auto_actions=None
            return {'task_id':task_id,'stage':'done','status':'released_after_operator_check'}
