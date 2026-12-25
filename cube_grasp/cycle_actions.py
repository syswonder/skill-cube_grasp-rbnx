# SPDX-License-Identifier: MulanPSL-2.0
"""Wire checked building blocks; verification is injected and must be real evidence."""
import numpy as np
from cube_grasp.robot.motion_executor import execute_path
from cube_grasp.robot.hand_executor import transition

class Actions:
    def __init__(self, adapter, paths, head, limits, hand_goal, cancelled, sleep, verify, timeout_s, head_age_s):
        self.adapter=adapter; self.paths=paths; self.head=head; self.limits=limits
        self.hand_goal=np.asarray(hand_goal,float); self.cancelled=cancelled; self.sleep=sleep
        self.verify_callback=verify; self.timeout_s=timeout_s; self.head_age_s=head_age_s
        if set(paths)!={'approach','descend','lift','place'}: raise ValueError('all four planned paths required')
    def dispatch(self,stage):
        if stage in self.paths:
            return execute_path(self.adapter,self.paths[stage],self.head,self.limits,self.cancelled,
                                timeout_s=self.timeout_s,head_age_s=self.head_age_s,sleep=self.sleep)
        if stage=='close': return transition(self.adapter,self.hand_goal,self.cancelled,self.sleep)
        if stage=='release': return transition(self.adapter,[0.]*6,self.cancelled,self.sleep)
        raise ValueError('invalid action')
    def verify(self,stage):
        return self.verify_callback(stage) is True
