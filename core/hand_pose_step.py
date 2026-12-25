#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Manual finger steps; no arm or camera access, no automatic hand poses."""
import json, math, subprocess, sys, termios, tty, time
from datetime import datetime
from pathlib import Path

AXES=('thumb_cmc_pitch','thumb_cmc_yaw','index_mcp_pitch','middle_mcp_pitch','ring_mcp_pitch','pinky_mcp_pitch')

def values(v):
    a=[float(x) for x in v]
    if len(a)!=6 or any(not math.isfinite(x) or x<0 or x>1 for x in a): raise ValueError('Invalid 6-axis feedback')
    return a

def check_can():
    iface='can1'; net=Path('/sys/class/net')/iface
    device=(net/'device').resolve(strict=True)
    ids=None
    for p in (device,*device.parents):
        if (p/'idVendor').exists() and (p/'idProduct').exists():
            ids=((p/'idVendor').read_text().strip().lower(),(p/'idProduct').read_text().strip().lower());break
    if ids!=('0c72','000c'):raise ValueError('can1 is not the verified hand PCAN adapter')
    data=json.loads(subprocess.run(['ip','-details','-json','link','show',iface],capture_output=True,text=True,check=True).stdout)[0]
    if 'UP' not in data.get('flags',[]) or data['linkinfo']['info_data']['bittiming']['bitrate']!=1000000:raise ValueError('can1 must already be UP at 1Mbps')

def read_key():
    fd=sys.stdin.fileno()
    if not sys.stdin.isatty():raise RuntimeError('Single-key control requires an interactive terminal')
    old=termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        return sys.stdin.read(1).lower()
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,old)

def main():
    check_can()
    print('HAND ONLY. No arm/camera movement. Clear hand area; keep emergency stop accessible.')
    print('Connection may initialize the hand. Q gradually opens the hand to home before closing CAN. Remove any object first.')
    if input('Type HAND to connect, or Enter to cancel: ').strip()!='HAND':return
    from beingbeyond_d1_edu_sdk.hand import DexHand
    hand=None
    try:
        hand=DexHand(hand_type='right',can_iface='can1')
        if tuple(hand.joint_names)!=AXES:raise ValueError('Unexpected hand axis order')
        current=values(hand.read_joint_pos());target=current.copy()
        print('Feedback (0 open, 1 closed):',current,flush=True)
        print('Press 1/2/3/4 to select thumb bend/thumb rotate/index/middle; +/= or - moves 0.02; P saves; Q exits. No Enter. Do not hold keys.',flush=True)
        axis=0
        while True:
            print(f'{AXES[axis]}> ',end='',flush=True)
            key=read_key()
            print(key,flush=True)
            if key=='=':key='+'
            if key=='q':
                print('Remove any object and clear the fingers. Press Y to open to HOME; any other key cancels.',flush=True)
                if read_key()!='y':print('Home cancelled; continuing.',flush=True);continue
                feedback=values(hand.read_joint_pos())
                if max(abs(a-b) for a,b in zip(feedback,target))>.08:
                    print('Feedback differs from last target by >0.08; home refused. Inspect and restart.',flush=True);continue
                while max(target)>.000001:
                    target=[max(0.,v-.02) for v in target]
                    hand.set_joint_pos(target)
                    time.sleep(.15)
                print('Home open target sent; verify fingers are open.',flush=True)
                break
            if key in ('1','2','3','4'):axis=int(key)-1;print('Selected',AXES[axis]);continue
            if key=='p':
                feedback=values(hand.read_joint_pos());folder=Path.home()/'yolo_obb_demo'/'hand_pose_records';folder.mkdir(parents=True,exist_ok=True)
                dest=folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                with dest.open('x',encoding='utf-8') as out:json.dump({'axis_names':AXES,'target_normalized':target,'feedback_normalized':feedback,'saved_local':datetime.now().astimezone().isoformat(),'note':'Operator-selected candidate; grasp and feedback freshness not verified.'},out,indent=2)
                print('SAVED:',dest,'target:',target,'feedback:',feedback,flush=True);continue
            if key not in ('+','-'):print('Use 1 2 3 4, +, -, P or Q');continue
            feedback=values(hand.read_joint_pos())
            if max(abs(a-b) for a,b in zip(feedback,target))>.08:print('Feedback differs from last target by >0.08; no command sent. Stop and inspect.');continue
            new=target.copy();new[axis]+= .02 if key=='+' else -.02
            if new[axis]<0 or new[axis]>1:print('Limit 0..1; no command sent');continue
            hand.set_joint_pos(new);target=new
            print('Commanded normalized target:',[round(x,3) for x in target],flush=True)
    finally:
        if hand is not None:hand.close_can();print('CAN closed. On unexpected error, home may not have completed.')

if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as e:print('Stopped:',e)
