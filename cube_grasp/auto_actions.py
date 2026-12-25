# SPDX-License-Identifier: MulanPSL-2.0
"""Approval-free automatic pick/place sequences over the same checked actions.

Stages are dispatched and arrival-verified exactly like the staged cycle; the
only difference is that no terminal approval is requested between stages.
Dispatch success is not arrival, closing the hand is not a verified grasp and
cached feedback cannot prove release: the final status is
'complete_unverified' and holding stays 'unknown'. Any failure latches
'blocked' with unknown state; the device lock then stays held for manual
disposal. This module imports no RPC, protobuf, or hardware code.
"""
import threading

PICK_STAGES=('approach','descend','close','lift')
PLACE_STAGES=('place','release','lift','retract')

class AutoRunner:
    def __init__(self):
        self._actions=None
        self.cancel_event=threading.Event()
        self.stage='idle'; self.holding='no'; self.reason=''; self.task_id=''; self.failure=None
    def bind(self,actions):
        if self._actions is not None: raise ValueError('actions already bound')
        self._actions=actions
    def snapshot(self):
        status={'idle':'idle','running':'in_progress','blocked':'unknown','done':'complete_unverified'}[self.stage]
        return {'stage':self.stage,'status':status,'reason':self.reason,'holding':self.holding,'task_id':self.task_id,
                'failure':self.failure}
    def evidence(self,stage):
        """Measured state at the failing stage; for diagnosis, so it never raises."""
        if stage is None or not hasattr(self._actions,'evidence'): return None
        try: return self._actions.evidence(stage)
        except Exception as exc: return {'stage':stage,'error':f'{type(exc).__name__}: {exc}'}
    def _block(self,reason,stage=None):
        self.failure=self.evidence(stage)
        self.stage='blocked'; self.reason=reason; self.holding='unknown'
        return self.snapshot()
    def run(self,stages,task_id):
        if self.stage!='idle': raise ValueError('runner already used')
        if tuple(stages) not in (PICK_STAGES,PLACE_STAGES): raise ValueError('unsupported stage sequence')
        if self._actions is None: raise ValueError('actions not bound')
        self.task_id=task_id; self.stage='running'
        for stage in stages:
            if self.cancel_event.is_set(): return self._block('stop_requested',stage)
            try:
                if stage=='close': self.holding='unknown'
                self._actions.dispatch(stage)
                if self.cancel_event.is_set(): return self._block('stop_requested; dispatched motion may continue',stage)
                # Truthiness like the staged cycle: RobotActions.verify may
                # return a numpy bool for close/release.
                if not self._actions.verify(stage): return self._block(stage+'_not_verified',stage)
            except Exception as exc:
                return self._block(stage+'_failed:'+type(exc).__name__+':'+str(exc),stage)
        self.stage='done'
        self.reason='each stage dispatched and arrival-checked; grasp, holding and release are unverified'
        return self.snapshot()
    def request_stop(self):
        self.cancel_event.set()
