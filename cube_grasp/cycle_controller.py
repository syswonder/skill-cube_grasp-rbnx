# SPDX-License-Identifier: MulanPSL-2.0
"""Explicit, non-resuming grasp-cycle controller; not exposed by the skill entry (main)."""
from dataclasses import dataclass
import threading
import time

@dataclass(frozen=True)
class Result:
    stage: str
    status: str
    reason: str
    holding: str

class Cycle:
    """Use injected checked actions/arrival observation; errors latch unknown state.

    An action's return only confirms dispatch; arrival and grasp evidence are
    separate callbacks. Releasing requires explicit table support confirmation.
    Caller must separately provide cross-process/device exclusivity and verify
    feedback freshness; this object cannot prove physical state.
    """
    def __init__(self, actions, *, clock=time.monotonic):
        self._actions=actions; self._clock=clock; self._lock=threading.Lock(); self.cancel_event=threading.Event()
        self.stage='idle'; self.holding='no'; self.reason=''; self._candidate=None
    def snapshot(self):
        return Result(self.stage,'unknown' if self.stage=='blocked' else ('complete_unverified' if self.stage=='done' else 'in_progress'),self.reason,self.holding)
    def _block(self, reason):
        self.stage='blocked'; self.reason=reason; self.holding='unknown'; return self.snapshot()
    def begin(self, candidate, expires_at):
        with self._lock:
            if self.stage!='idle': raise ValueError('cycle already used')
            if not candidate or not isinstance(expires_at,(int,float)) or not self._clock()<expires_at: raise ValueError('candidate absent or expired')
            self._candidate=candidate; self._expires=expires_at; self.stage='confirm'; return self.snapshot()
    def confirm(self, candidate_id):
        with self._lock:
            if self.stage!='confirm' or candidate_id!=self._candidate: raise ValueError('confirmation does not match candidate')
            if self._clock()>=self._expires: return self._block('candidate_expired')
            self.stage='approach'; return self.snapshot()
    def step(self, stage, *, confirmed=False):
        with self._lock:
            if stage!=self.stage: raise ValueError('unexpected stage')
            if self.cancel_event.is_set(): return self._block('stop_requested')
            if stage not in ('approach','descend','close','lift','place','release'): raise ValueError('invalid stage')
            if stage in ('lift','place','release') and confirmed is not True: return self._block('operator_confirmation_required')
            if stage=='approach' and self._clock()>=self._expires: return self._block('candidate_expired')
            try:
                if stage=='close': self.holding='unknown'
                self._actions.dispatch(stage)
                if self.cancel_event.is_set(): return self._block('stop_requested')
                if not self._actions.verify(stage): return self._block(stage+'_not_verified')
                if stage=='close': self.holding='unknown'
                if stage=='lift': self.holding='unknown'  # FK arrival alone cannot prove grasp
                if stage=='release': self.holding='unknown'  # cached feedback cannot prove release
                self.stage={'approach':'descend','descend':'close','close':'lift','lift':'place','place':'release','release':'done'}[stage]
                return self.snapshot()
            except Exception as exc:
                return self._block(stage+'_failed:'+type(exc).__name__+':'+str(exc))
    def request_stop(self):
        # Can be called while step() owns the lock; callbacks observe this event.
        self.cancel_event.set()

    def stop(self):
        self.request_stop()
        with self._lock:
            if self.stage in ('idle','done','blocked'): raise ValueError('cycle not active')
            return self._block('stop_requested')
