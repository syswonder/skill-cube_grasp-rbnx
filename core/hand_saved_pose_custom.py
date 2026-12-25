#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Manually apply recorded grasp pose/open pose; no arm or camera access."""
import argparse,json,sys,termios,tty,time,select
from pathlib import Path
import numpy as np
from hand_pose_step import AXES,values,check_can,read_key

RECORD=Path.home()/'yolo_obb_demo/hand_pose_records/20261129_171051_115404.json'

def load_pose(path=RECORD):
    data=json.loads(path.read_text(encoding='utf-8'))
    if tuple(data['axis_names'])!=AXES:raise ValueError('Saved hand axis order does not match SDK')
    return values(data['target_normalized'])

def desired_pose(key,current,saved):
    current=values(current);saved=values(saved)
    if key=='t':
        # Only thumb opposition axis; all other targets preserved.
        result=current.copy();result[1]=saved[1];return result
    if key=='g':return saved
    if key=='o':return [0.]*6
    raise ValueError('Unknown hand pose command')

def ramp(hand,start,goal,stop_requested,sleep=time.sleep):
    target=np.asarray(values(start),float);goal=np.asarray(values(goal),float)
    while np.max(np.abs(goal-target))>1e-8:
        if stop_requested():
            print('STOPPED: no further hand commands; current pose held',flush=True);return target.tolist(),False
        feedback=np.asarray(values(hand.read_joint_pos()))
        if np.max(np.abs(feedback-target))>.08:
            print('STOPPED: feedback differs from previous target by >0.08',flush=True);return target.tolist(),False
        target=target+np.clip(goal-target,-.02,.02)
        hand.set_joint_pos(target.tolist());sleep(.15)
    return target.tolist(),True

def main():
    parser=argparse.ArgumentParser(description='Apply an explicitly selected saved hand pose')
    parser.add_argument('--record',type=Path,required=True,help='Path printed by P when saving pose')
    args=parser.parse_args()
    check_can();goal=load_pose(args.record)
    print('Using saved hand pose:',args.record,flush=True)
    print('Saved grasp pose is CLOSED: use only with hand clear of objects, then open before descent.')
    print('T = saved thumb opposition only; G = recorded grasp; O = open. Y confirms; X stops; Q disconnects without movement.')
    if input('Type HAND to connect, Enter cancels: ').strip()!='HAND':return
    from beingbeyond_d1_edu_sdk.hand import DexHand
    hand=None
    try:
        hand=DexHand(hand_type='right',can_iface='can1')
        if tuple(hand.joint_names)!=AXES:raise ValueError('Unexpected SDK axis order')
        target=values(hand.read_joint_pos());print('Current feedback:',target,flush=True)
        while True:
            print('T thumb | G grasp | O open | Q disconnect > ',end='',flush=True);key=read_key();print(key,flush=True)
            if key=='q':break
            if key not in ('t','g','o'):continue
            print({'t':'Thumb opposition moves to the saved grasp angle; all other targets are preserved.','g':'Hand CLOSES to the saved grasp pose.','o':'Hand OPENS and releases objects.'}[key]+' Clear fingers and observe; press Y to proceed.',flush=True)
            if read_key()!='y':print('Cancelled');continue
            fd=sys.stdin.fileno();old=termios.tcgetattr(fd)
            try:
                tty.setcbreak(fd)
                def stop():
                    if select.select([sys.stdin],[],[],0)[0]:
                        char=sys.stdin.read(1).lower()
                        return char in ('x','q','\x1b')
                    return False
                target,done=ramp(hand,target,desired_pose(key,target,goal),stop)
            finally:termios.tcsetattr(fd,termios.TCSADRAIN,old)
            print('Target sent:',np.round(target,3).tolist(),'complete=',done,'; physical position/contact not verified',flush=True)
    finally:
        if hand is not None:hand.close_can();print('CAN disconnected; no open or home command sent.',flush=True)

if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError,KeyError) as e:print('Stopped:',e)
