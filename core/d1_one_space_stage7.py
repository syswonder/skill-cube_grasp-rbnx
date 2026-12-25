#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Single-cycle D1 EDU grasp. By default only preflight, with no devices."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

import red_cube_stage7_descent_diagnostic as motion
from edu_arm import EduArm, model
from hand_saved_pose_custom import AXES, check_can, desired_pose, load_pose, ramp, values

# Packaged copies of the records this script defaults to.
DEMO = Path(__file__).resolve().parent.parent / 'models'
FACTOR = motion.UPSTREAM_SAG_FACTOR
# Inference interpreter (needs ultralytics) and the packaged single-frame worker.
YOLO_PYTHON = os.environ.get('D1_YOLO_PYTHON') or sys.executable
YOLO_WORKER = Path(__file__).resolve().parent / 'yolo_worker/yolo_stream_worker.py'


def load_alignment(path, calib):
    data = json.loads(path.read_text(encoding='utf-8'))
    if data['calibration_sha256'] != hashlib.sha256(calib.read_bytes()).hexdigest():
        raise ValueError('Alignment record calibration does not match')
    pixel = np.asarray(data['detection']['center_xy'], float)
    adjust = np.asarray(data['base_xy_adjustment_mm'], float)
    offset = np.array([data['initial_grasp_offset_w_mm'],data['initial_grasp_offset_a_mm']])
    dz = data['base_z_adjustment_mm']
    if (pixel.shape != (2,) or adjust.shape != (2,) or
        not np.isfinite(np.r_[pixel,adjust,offset,dz]).all() or
        data['hover_above_reference_plane_mm'] != 100 or
        data['detection_height_assumption_mm'] != 25 or
        np.any(np.abs(adjust)>40) or np.any(np.abs(offset)>100) or not -80 <= dz <= -40):
        raise ValueError('Invalid saved single-point alignment')
    return pixel, (offset+adjust+np.array([0.,-8.]))/1000., (dz-10.)/1000.


class LiveDetector:
    """Keep the GPU model loaded, with one frame being processed at a time."""

    def __init__(self):
        command = [YOLO_PYTHON, '-B', str(YOLO_WORKER)]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.latest = None
        self.error = None
        self.sequence = 0

    def infer(self, frame, stamp, seq):
        import cv2
        ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError('Cannot encode camera frame')
        payload = {'id':seq, 'jpeg':base64.b64encode(encoded).decode('ascii')}
        self.process.stdin.write(json.dumps(payload)+'\n')
        self.process.stdin.flush()
        for line in self.process.stdout:
            if line.startswith('RESULT_JSON='):
                data = json.loads(line.split('=',1)[1])
                if data.get('id') != seq or data.get('error'):
                    raise RuntimeError('Unexpected detector response')
                return stamp, frame, [d for d in data['detections'] if d['class_name']=='red_cube']
        raise RuntimeError('YOLO worker exited')

    def update(self, frame, stamp):
        if self.pending is not None and self.pending.done():
            try:
                self.latest = self.pending.result()
            except (ValueError, RuntimeError, OSError) as exc:
                self.error = str(exc)
                self.latest = None
            self.pending = None
        if self.pending is None and self.error is None:
            self.sequence += 1
            self.pending = self.pool.submit(self.infer, frame.copy(), stamp, self.sequence)

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.process.stdin.close()
        self.process.stdout.close()


def z_compensated(target):
    shifted = target.copy()
    shifted[2,3] += motion.sag_z(shifted[:3,3],FACTOR)
    return shifted


def check_pose(actual, goal, position_tolerance=.004, angle_tolerance_deg=3.):
    pos = float(np.linalg.norm(actual[:3,3]-goal[:3,3]))
    angle = Rotation.from_matrix(actual[:3,:3]@goal[:3,:3].T).magnitude()
    return pos<=position_tolerance and angle<=np.deg2rad(angle_tolerance_deg)


def vertical_plan(kin,head,q,start,end,limits):
    commands = []
    count = max(1,int(np.ceil(abs(end[2,3]-start[2,3])/.005)))
    for fraction in np.linspace(0.,1.,count+1)[1:]:
        target = end.copy()
        target[2,3] = (1-fraction)*start[2,3]+fraction*end[2,3]
        target = z_compensated(target)
        solved,_,_ = motion.solve_local(kin,head,q,target,limits)
        cmd = np.r_[head,solved]
        if (not np.isfinite(cmd).all() or np.any(cmd<limits[:,0]) or
            np.any(cmd>limits[:,1]) or np.max(np.abs(solved-q))>np.deg2rad(10.) or
            not check_pose(kin.ee_in_base(head,solved),target)):
            raise ValueError('Vertical path failed joint or pose check')
        commands.append(cmd)
        q=solved
    return commands


def optical_center(kin, head, q):
    camera=kin.camera_in_base(head,q)
    return camera[:3,3]+camera[:3,:3]@np.array([.068,.009,-.015])


def target_poses(cal,pixel,alignment,optical):
    _,offset,dz=alignment
    mapped=motion.map_pixel(cal,pixel,optical,25.,[0.,0.,0.],allow_extrapolation=True)
    hp=np.linalg.solve(cal[0],np.r_[mapped['reference_equivalent_xy_m'],1.])
    if not np.isfinite(hp).all() or abs(hp[2])<1e-10:
        raise ValueError('Invalid corrected pixel')
    hover=motion.pixel_target(cal,hp[:2]/hp[2],.10,800.)
    hover[:2,3]+=offset
    grasp=hover.copy()
    grasp[2,3]+=dz
    lift=grasp.copy()
    lift[2,3]+=.050
    return hover,grasp,lift


def grasp_preview_pixel(cal,optical,xy):
    a,b,c = cal[1]
    elevated = np.r_[xy,a*xy[0]+b*xy[1]+c+.025]
    ray = elevated-optical
    normal = np.array([-a,-b,1.])
    denom = float(normal@ray)
    if abs(denom)<1e-9:
        raise ValueError('Projection ray parallel to reference plane')
    t = (c-float(normal@optical))/denom
    if t<=0:
        raise ValueError('Projection behind camera')
    point = optical + t*ray
    hp = np.linalg.solve(cal[0],np.r_[point[:2],1.])
    if not np.isfinite(hp).all() or abs(hp[2])<1e-10:
        raise ValueError('Invalid grasp preview')
    return hp[:2]/hp[2]


def plan_cycle(kin,head,q,limits,cal,pixel,alignment):
    hover,grasp,lift=target_poses(cal,pixel,alignment,optical_center(kin,head,q))
    approach=motion.goto_plan(kin,head,q,hover,limits,sag_factor=FACTOR)
    down=vertical_plan(kin,head,approach[-1][2:],hover,grasp,limits)
    up=vertical_plan(kin,head,down[-1][2:],grasp,lift,limits)
    vertical_plan(kin,head,up[-1][2:],lift,grasp,limits)
    return (hover,grasp,lift),(approach,down,up)


def arrived(arm,target,phase):
    deadline=time.monotonic()+2.
    stable=0
    while True:
        q,dq=arm.state()
        actual=arm.pose(q)
        if (check_pose(actual,z_compensated(target), .010 if phase=='hover' else .004) and
            np.max(np.abs(q[:2]-arm.head))<=np.deg2rad(1.) and
            np.max(np.abs(dq))<=np.deg2rad(10.)):
            stable+=1
            if stable>=3:
                return actual
        else:
            stable=0
        if time.monotonic()>=deadline:
            raise RuntimeError(f'{phase}: Cartesian arrival unverified; xyz_error_mm={np.round((actual[:3,3]-z_compensated(target)[:3,3])*1000,2).tolist()} head_error_deg={np.rad2deg(np.max(np.abs(q[:2]-arm.head))):.2f} speed_deg_s={np.rad2deg(np.max(np.abs(dq))):.2f}')
        time.sleep(.1)

class HomeRequested(motion.MotionCancelled):
    pass


def run_live(args,cal,alignment,hand_goal):
    import cv2
    from camera import Camera
    from beingbeyond_d1_edu_sdk.hand import DexHand

    check_can()
    if input('Clear the workspace. Type CONNECT to prepare the robot: ').strip()!='CONNECT':
        return
    probe=subprocess.run(
        [sys.executable,'-B','-c','import cv2; cv2.namedWindow("Display check"); cv2.destroyAllWindows()'],
        capture_output=True,timeout=10)
    if probe.returncode:
        raise RuntimeError('Display check failed')
    head=np.asarray(cal[-1]['head_rad'],float)
    cam=arm=hand=detector=None
    optical=None
    home_requested=False
    holding=False
    used=False
    at_place=False
    grasp=None
    window='D1 EDU one-space grasp'
    status='SPACE: grasp | P: put back | X: stop | Q: home'

    def poll(label):
        try:
            if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
                if not holding:
                    return ord('q')
                cv2.namedWindow(window)
                raise motion.MotionCancelled('Window closed while object may be held')
            frame,_=cam.snapshot()
            now=time.monotonic()
            if detector is not None and not used:
                detector.update(frame,now)
                if detector.error:
                    label='YOLO error | Q: home'
                elif detector.latest is None or now-detector.latest[0]>2.:
                    label='Waiting for fresh YOLO | X: stop | Q: home'
                else:
                    _,image,reds=detector.latest
                    frame=image.copy()
                    for item in reds:
                        box=np.rint(item['corners_xy']).astype(np.int32)
                        cv2.polylines(frame,[box],True,(0,255,0),2)
                    if len(reds)==1:
                        px=np.asarray(reds[0]['center_xy'],float)
                        u,v=(int(round(v)) for v in px)
                        cv2.circle(frame,(u,v),5,(0,0,255),-1)
                        try:
                            _,grasp_preview,_=target_poses(cal,px,alignment,optical)
                            center=grasp_preview_pixel(cal,optical,grasp_preview[:2,3])
                            if (0<=center[0]<frame.shape[1] and 0<=center[1]<frame.shape[0]):
                                pos=tuple(int(round(v)) for v in center)
                                cv2.drawMarker(frame,pos,(255,255,0),cv2.MARKER_CROSS,22,2)
                                cv2.putText(frame,'Grasp (P offset)',(min(pos[0]+8,485),max(pos[1]-8,44)),
                                            cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,0),1)
                            else:
                                label='P-offset grasp center is outside camera view | Q: home'
                        except (ValueError,np.linalg.LinAlgError):
                            label='Move cube into calibration area | SPACE: retry | Q: home'
                    else:
                        label='Place one visible red cube | SPACE: retry | Q: home'
            cv2.putText(frame,label,(8,24),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
            cv2.imshow(window,frame)
            key=cv2.waitKey(20)&0xff
            return ord(chr(key).lower()) if ord('A')<=key<=ord('Z') else key
        except cv2.error as exc:
            raise RuntimeError('Camera window unavailable') from exc

    def update(label):
        key=poll(label.replace('Q/ESC cancels and homes','X stops, Q exits'))
        if key==ord('q'):
            raise HomeRequested('Home requested')
        if key in (27,ord('x')):
            raise motion.MotionCancelled('Stopped; no further sequence moves')

    def hand_move(goal, thumb_preparation=False):
        def stop_requested():
            update('Hand moving | X stop | Q exit')
            return False

        start=values(hand.read_joint_pos())
        if thumb_preparation:
            start=np.asarray(start,float)
            target=np.asarray(values(goal),float)
            for fraction in (1./3.,2./3.,1.):
                stop_requested()
                intermediate=start+(target-start)*fraction
                hand.set_joint_pos(intermediate.tolist())
                deadline=time.monotonic()+3.
                while True:
                    stop_requested()
                    feedback=np.asarray(values(hand.read_joint_pos()))
                    if np.max(np.abs(feedback-intermediate))<=.08:
                        break
                    if time.monotonic()>=deadline:
                        raise RuntimeError('Thumb preparation did not reach intermediate target')
                    time.sleep(.05)
        else:
            _,complete=ramp(hand,start,goal,stop_requested)
            if not complete:
                raise RuntimeError('Hand transition stopped')

    try:
        cam=Camera(args.camera)
        cv2.namedWindow(window)
        cv2.imshow(window,cam.snapshot()[0])
        cv2.waitKey(20)
        try:
            arm=EduArm(args.urdf,args.device)
            update('Preparing arm | X stop | Q exit')
            arm.initialize_example2()
            update('Restoring camera view | X stop | Q exit')
            q,_=arm.state()
            q[:2]=head
            arm.dispatch(q,timeout=30.)
            arm.head=head.copy()
            arm.wait_head(head)
            arm.prepare_original(update=lambda i,n:update(f'Preparing {i}/{n}'))
            q,pose=arm.settled()
            pose[:3,:3]=Rotation.from_euler('xyz',cal[-1]['ee_rpy_rad']).as_matrix()
            align=motion.goto_plan(arm.kin,head,q[2:],pose,arm.limits)
            motion.execute(arm,align,update)
            arm.lock_head()
            if np.max(np.abs(arm.head-head))>np.deg2rad(1.):
                raise RuntimeError('Head did not reach the calibration view')
        except HomeRequested:
            return
        except motion.MotionCancelled as exc:
            print(f'Stopped: {exc}',flush=True)
            while poll('Stopped during preparation | Q: exit and home') != ord('q'):
                pass
            return
        hand=DexHand(hand_type='right',can_iface='can1')
        if tuple(hand.joint_names)!=AXES:
            raise RuntimeError('Unexpected SDK hand joint order')
        hand.set_speed([1.0]*6)
        print('Hand speed set to SDK example setting: 1.0 for all six joints',flush=True)
        q,_=arm.state()
        optical=optical_center(arm.kin,arm.head,q[2:])
        _,ready_pose=arm.settled()
        detector=LiveDetector()
        print('Red dot: detector center. Cyan cross: P-offset target. SPACE grasps; P puts back and prepares for the next grasp.',flush=True)
        while True:
            try:
                key=ord('q') if home_requested else poll(status)
                home_requested=False
                if key==ord('q') and not holding:
                    break
                if holding and key in (ord('b'),ord('p'),ord('q')):
                    if not at_place:
                        q,actual=arm.settled()
                        start=grasp.copy()
                        start[2,3]=actual[2,3]-motion.sag_z(actual[:3,3],FACTOR)
                        if abs(start[2,3]-grasp[2,3])>.065 or not check_pose(actual,z_compensated(start)):
                            raise RuntimeError('Return rejected: arm outside short vertical return envelope')
                        back=vertical_plan(arm.kin,arm.head,q[2:],start,grasp,arm.limits)
                        motion.execute(arm,back,update)
                        arrived(arm,grasp,'grasp/return')
                        at_place=True
                        status='P: release and prepare | O: ungrip | Q: ungrip and home'
                    if key==ord('b'):
                        continue
                if holding and key==ord('p') and at_place:
                    print('Releasing cube at recorded placement position',flush=True)
                    hand_move([0.]*6)
                    holding=False
                    q,_=arm.settled()
                    back_to_ready=motion.goto_plan(arm.kin,arm.head,q[2:],ready_pose,arm.limits)
                    motion.execute(arm,back_to_ready,update)
                    q,_=arm.settled()
                    optical=optical_center(arm.kin,arm.head,q[2:])
                    detector.latest=None
                    at_place=False
                    grasp=None
                    used=False
                    status='SPACE: grasp | P: put back | X: stop | Q: home'
                    print('Ready for next grasp. Press SPACE.',flush=True)
                    continue
                if holding and key in (ord('o'),ord('q')) and at_place:
                    if input('Type SUPPORTED after confirming the cube is on the table: ').strip()=='SUPPORTED':
                        hand_move([0.]*6)
                        holding=False
                        if key==ord('q'):
                            break
                        status='Finished | Q: home'
                    continue
                if key==27:
                    used=True
                    status='Stopped | Q: exit and home'
                    continue
                if key==ord('x'):
                    used=True
                    status='Stopped | Q: exit and home'
                    continue
                if key!=32 or used:
                    continue
                latest=detector.latest
                if latest is None or time.monotonic()-latest[0]>2. or len(latest[2])!=1:
                    print('No single clear red cube detected; move the cube into view, wait for a detection and press SPACE again.',flush=True)
                    status='Place one visible red cube | SPACE: retry | Q: home'
                    continue
                used=True
                q,_=arm.settled()
                if np.max(np.abs(q[:2]-head))>np.deg2rad(1.):
                    raise ValueError('Head is outside the calibration view')
                stamp,_,reds=latest
                pixel=np.asarray(reds[0]['center_xy'],float)
                try:
                    poses,paths=plan_cycle(arm.kin,arm.head,q[2:],arm.limits,cal,pixel,alignment)
                except ValueError as exc:
                    message=str(exc)
                    outside_hull=message == 'Pixel outside calibration sample hull; extrapolation refused'
                    outside_coverage=message.startswith('Click ') and 'px outside calibration coverage; allowed margin=' in message
                    if not (outside_hull or outside_coverage):
                        raise
                    print('Detection outside the calibrated area; move the cube to a visible, calibrated position, wait for a detection and press SPACE again.',flush=True)
                    detector.latest=None
                    used=False
                    status='Move cube into calibration area | SPACE: retry | Q: home'
                    continue
                if time.monotonic()-stamp>20.:
                    raise RuntimeError('Detection expired before movement')
                hover,grasp,lift=poses
                approach,down,up=paths
                update('Target preflight passed | X stop')
                hand_move(desired_pose('t',values(hand.read_joint_pos()),hand_goal), thumb_preparation=True)
                if time.monotonic()-stamp>25.:
                    raise RuntimeError('Detection expired before approach')
                motion.execute(arm,approach,update)
                arrived(arm,hover,'hover')
                motion.execute(arm,down,update)
                before=arrived(arm,grasp,'grasp/return')
                holding=True
                hand_move(hand_goal)
                q,before=arm.settled()
                grasp=before.copy()
                grasp[2,3]-=motion.sag_z(grasp[:3,3],FACTOR)
                lift=grasp.copy()
                lift[2,3]+=.050
                up=vertical_plan(arm.kin,arm.head,q[2:],grasp,lift,arm.limits)
                vertical_plan(arm.kin,arm.head,up[-1][2:],lift,grasp,arm.limits)
                print(f"LIFT starting: planned 50 mm from feedback z={before[2,3]*1000:.2f} mm; steps={len(up)}",flush=True)
                motion.execute(arm,up,update)
                print("LIFT commands sent",flush=True)
                after=arrived(arm,lift,'lift')
                if after[2,3]-before[2,3]<.004:
                    raise RuntimeError('Measured lift was less than 4 mm')
                print(f'LIFT feedback FK change mm: {(after[2,3]-before[2,3])*1000:.2f}',flush=True)
                status='P: put back and prepare | Q: put back and home'
                print('Lift ended. Check that the whole cube is clear of the table.',flush=True)
            except HomeRequested:
                used=True
                home_requested=True
            except (ValueError,RuntimeError,OSError,subprocess.SubprocessError,KeyboardInterrupt,EOFError) as exc:
                print(f'Stopped: {exc}',flush=True)
                status='Object may be held | P: put back | Q: home' if holding else 'Stopped | Q: home'
    finally:
        try:
            if arm is not None and not holding:
                arm.close()
        finally:
            if hand is not None and not holding:
                hand.close_can()
            if cam is not None:
                cam.close()
            if detector is not None:
                detector.close()
            cv2.destroyAllWindows()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live',action='store_true',help='Enable live robot control')
    p.add_argument('--calib',type=Path,default=motion.ROOT/'handeye_calib.npz')
    p.add_argument('--alignment',type=Path,default=DEMO/'grasp_offsets/20261130_165328_503503.json')
    p.add_argument('--hand-record',type=Path,default=DEMO/'hand_pose_records/20261130_144106_345087.json')
    p.add_argument('--camera',default=motion.CAMERA,required=not motion.CAMERA)
    p.add_argument('--urdf',type=Path,default=motion.URDF)
    p.add_argument('--device',default=motion.SERIAL,required=not motion.SERIAL)
    args=p.parse_args()
    cal=motion.load(args.calib)
    meta=cal[-1]
    if ((meta.get('eye'),meta.get('width'),meta.get('height'),meta.get('image_geometry')) !=
        ('left',640,480,'raw_left_eye') or Path(meta['urdf']).resolve()!=args.urdf.resolve() or
        meta['camera_device']!=args.camera):
        raise ValueError('Calibration must match the left-eye camera and URDF')
    alignment=load_alignment(args.alignment,args.calib)
    hand_goal=load_pose(args.hand_record)
    head=np.asarray(meta['head_rad'],float)
    kin,_,limits=model(args.urdf)
    prep,_=motion.plan(kin,head,np.deg2rad([0,-60,60,0,0,0]),limits)
    _,paths=plan_cycle(kin,head,prep[-1][2:],limits,cal,alignment[0],alignment)
    print('Saved-point preflight passed. Hover/down/lift steps:',[len(s) for s in paths],flush=True)
    if args.live:
        run_live(args,cal,alignment,hand_goal)
    else:
        print('Offline only. No devices opened.')


if __name__=='__main__':
    try:
        main()
    except (ValueError,RuntimeError,OSError,subprocess.SubprocessError) as exc:
        print(f'Error: {exc}',file=sys.stderr)
        raise SystemExit(1)
