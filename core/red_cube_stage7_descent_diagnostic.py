#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Click-to-hover validation for D1 EDU. --dry-run never opens hardware."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
import tempfile
from datetime import datetime
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from geometry import load, project, inside
from offline_pixel_map import map_pixel
from preparation import solve_local, plan
from calibrate_handeye import ROOT, URDF, SERIAL, CAMERA


def pixel_target(calibration, uv, offset, margin_px=0.):
    H, plane, pixels, world, meta = calibration
    if len(uv)!=2 or not np.isfinite(uv).all() or not (0<=uv[0]<640 and 0<=uv[1]<480):
        raise ValueError('Click must be within the 640x480 camera image')
    if not np.isfinite(offset) or not .02 <= offset <= .15:
        raise ValueError('Hover offset must be 0.02..0.15m above the recorded reference plane')
    import cv2
    if not np.isfinite(margin_px) or not 0<=margin_px<=800:
        raise ValueError('Pixel margin must be 0..800')
    hull=cv2.convexHull(np.asarray(pixels,np.float32))
    distance=cv2.pointPolygonTest(hull,tuple(map(float,uv)),True)
    if distance < -margin_px:
        raise ValueError(f'Click {-distance:.1f}px outside calibration coverage; allowed margin={margin_px:g}px')
    xy = project(H, [uv])[0]
    R = Rotation.from_euler('xyz',meta['ee_rpy_rad']).as_matrix()
    point = np.r_[xy, float(plane @ np.r_[xy,1.])+offset]
    T = np.eye(4); T[:3,:3]=R
    # H maps to the chosen reference point, not necessarily the SDK EE origin.
    T[:3,3]=point-R@np.asarray(meta['reference_offset_ee_m'],float)
    if not np.isfinite(T).all():raise ValueError('Invalid target')
    return T


def offset_grasp_target(target, offset_mm, lateral_mm):
    target=np.asarray(target,float)
    if target.shape!=(4,4) or not np.isfinite(target).all():raise ValueError('Invalid grasp target')
    if not np.isfinite(offset_mm) or not 0<=offset_mm<=100:raise ValueError('W-direction grasp offset must be 0..100 mm')
    if not np.isfinite(lateral_mm) or abs(lateral_mm)>100:raise ValueError('A-direction offset must be within +/-100 mm')
    result=target.copy();result[0,3]+=float(offset_mm)/1000.;result[1,3]+=float(lateral_mm)/1000.
    return result

# Same factor and cubic model used by syswonder's D1 vertical grasp skill.
# See block_grasp/config.py and vertical_grasp_object_skill/controller.py.
UPSTREAM_SAG_FACTOR = 0.3  # m^-2; XY coordinates and resulting correction are in metres.


def sag_z(position, factor):
    return factor * float(np.hypot(position[0], position[1])) ** 3


def goto_plan(kin, head, seed, target, limits, *, sag_factor=0.):
    """Lift -> horizontal transit -> descend to hover, all planned first."""
    q=np.asarray(seed,float).copy(); start=kin.ee_in_base(head,q).copy()
    start[2,3]-=sag_z(start[:3,3],sag_factor)
    clearance=max(float(start[2,3]),float(target[2,3]),.24)
    up=start.copy();up[2,3]=clearance
    across=target.copy();across[2,3]=clearance
    poses=[start,up,across,target];commands=[]
    for A,B in zip(poses,poses[1:]):
        angle=Rotation.from_matrix(B[:3,:3]@A[:3,:3].T).magnitude()
        count=max(1,int(np.ceil(np.linalg.norm(B[:3,3]-A[:3,3])/.002)),int(np.ceil(angle/np.deg2rad(1))))
        rotations=Slerp([0.,1.],Rotation.from_matrix(np.array([A[:3,:3],B[:3,:3]])))
        for f in np.linspace(0,1,count+1)[1:]:
            T=np.eye(4);T[:3,3]=(1-f)*A[:3,3]+f*B[:3,3];T[:3,:3]=rotations(float(f)).as_matrix()
            T[2,3]+=sag_z(T[:3,3],sag_factor)
            s,_,_=solve_local(kin,head,q,T,limits)
            if np.max(np.abs(s-q))>np.deg2rad(10):raise ValueError('Planned joint jump >10deg')
            commands.append(np.r_[head,s]);q=s
    F=kin.ee_in_base(head,q)
    compensated=target[:3,3].copy()
    compensated[2]+=sag_z(compensated,sag_factor)
    if np.linalg.norm(F[:3,3]-compensated)>.003:
        raise ValueError('Final target error exceeds 3mm')
    return commands


class MotionCancelled(RuntimeError):
    pass


def execute(arm, commands, update):
    for i,cmd in enumerate(commands):
        tick=time.monotonic()
        update(f'Moving {i+1}/{len(commands)}; Q/ESC cancels and homes')
        q,_=arm.state()
        if np.max(np.abs(q[:2]-arm.head))>np.deg2rad(1):raise RuntimeError('Head moved')
        if np.max(np.abs(cmd[2:]-q[2:]))>np.deg2rad(10):
            arm.settled();q,_=arm.state()
            if np.max(np.abs(cmd[2:]-q[2:]))>np.deg2rad(10):raise RuntimeError('Tracking lag >10deg')
        previous=arm.last_target.copy();arm.dispatch(cmd,wait=False)
        duration=max(.05,float(np.max(np.abs(cmd[2:]-previous[2:])))/getattr(arm,'path_speed',.20))
        # UI and feedback time count toward pacing instead of being added to it.
        time.sleep(max(0.,duration-(time.monotonic()-tick)))
    # The loop already dispatched the final target. Wait for it without
    # sending the same target a second time; preserve original SDK tolerances.
    final=np.asarray(commands[-1],float)
    reached=arm.robot.wait_until_reached(final.tolist(),active_joint_indices=range(8),
        pos_tol_deg=10.0,vel_tol_deg_s=20.0,timeout_s=8.0)
    if reached is None:raise RuntimeError('SDK wait timed out or returned no feedback; ending session')
    arm.settled()


def vertical_step(key, step_m):
    # link0 +Z increases height, consistent with the hover and lift targets.
    return {ord('r'): step_m, ord('f'): -step_m}[key]


def jog_target(actual, delta_xyz, *, sag_factor=0.):
    target = np.asarray(actual, dtype=float).copy()
    delta = np.asarray(delta_xyz, dtype=float)
    if target.shape != (4, 4) or delta.shape != (3,) or not np.isfinite(target).all() or not np.isfinite(delta).all():
        raise ValueError('Invalid pose or jog increment')
    target[2,3] -= sag_z(target[:3,3],sag_factor)
    target[:3, 3] += delta
    target[2,3] += sag_z(target[:3,3],sag_factor)
    return target


def lift_report(before, goal, planned, after):
    base_z = before[2,3]
    return (f'LIFT requested_mm={(goal[2,3]-base_z)*1000:+.2f} '
            f'planned_mm={(planned[2,3]-base_z)*1000:+.2f} '
            f'feedback_mm={(after[2,3]-base_z)*1000:+.2f}')


def lift_joint_report(before, command, after):
    planned = np.rad2deg(np.asarray(command)[2:] - np.asarray(before)[2:])
    measured = np.rad2deg(np.asarray(after)[2:] - np.asarray(before)[2:])
    planned_text = ' '.join(f'{v:+.2f}' for v in planned)
    measured_text = ' '.join(f'{v:+.2f}' for v in measured)
    return f'LIFT JOINTS J1..J6 delta_deg planned=[{planned_text}] feedback=[{measured_text}]'


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calib',type=Path,default=ROOT/'handeye_calib.npz',help='Explicit calibration recommended; default selects latest .npz')
    p.add_argument('--device',default=SERIAL,required=not SERIAL);p.add_argument('--camera',default=CAMERA,required=not CAMERA)
    p.add_argument('--urdf',type=Path,default=URDF)
    p.add_argument('--z-offset',type=float,default=.10,help='Hover above recorded reference plane, metres (default .05)')
    p.add_argument('--pixel-margin',type=float,default=0.,help='Allow full 640x480 image by default; 0 restores sampled-hull restriction')
    p.add_argument('--grasp-offset-x-mm',type=float,default=70.,help='Forward W-direction candidate offset, mm (default 70)')
    p.add_argument('--grasp-offset-y-mm',type=float,default=15.,help='Left A-direction candidate offset, mm (default 15)')
    p.add_argument('--dry-run',type=float,nargs=2,metavar=('U','V'),help='Plan one pixel offline, never connect devices')
    p.add_argument('--lift-check', action='store_true',
                   help='Print one lift result per R press, after a short feedback delay')
    p.add_argument('--gravity-sag', action='store_true',
                   help='Use the upstream D1 cubic Z compensation with factor 0.3 m^-2')
    args=p.parse_args(argv)
    sag_factor=UPSTREAM_SAG_FACTOR if args.gravity_sag else 0.
    if not np.isfinite(args.grasp_offset_x_mm) or not 0<=args.grasp_offset_x_mm<=100:p.error('grasp offset must be 0..100mm')
    if not np.isfinite(args.grasp_offset_y_mm) or abs(args.grasp_offset_y_mm)>100:p.error('A-direction offset must be within +/-100mm')
    print(f'Candidate offsets: W {args.grasp_offset_x_mm:+.1f}mm, A {args.grasp_offset_y_mm:+.1f}mm; not calibrated or collision checked',flush=True)
    if args.calib is None:
        choices=sorted(ROOT.glob('*.npz'),key=lambda x:x.stat().st_mtime,reverse=True)
        if not choices:raise ValueError('No calibration file found')
        args.calib=choices[0]
    calibration=load(args.calib);meta=calibration[-1]
    if (meta.get('eye'),meta.get('width'),meta.get('height'),meta.get('image_geometry')) != ('left',640,480,'raw_left_eye'):
        raise ValueError('Expected raw left-eye 640x480 calibration')
    saved_urdf=Path(meta['urdf'])
    if args.urdf.resolve()!=saved_urdf.resolve():raise ValueError('URDF differs from calibration')
    if args.camera!=meta['camera_device']:raise ValueError('Camera differs from calibration')
    head=np.asarray(meta['head_rad'],float)
    print('Calibration:',args.calib)
    print('Restoring measured head degrees:',np.rad2deg(head).tolist())
    print('EE reference plane, not measured table height. Hover offset:',args.z_offset,'m')
    if not .02<=args.z_offset<=.15:raise ValueError('Offset must be 0.02..0.15m')
    if not np.isfinite(args.pixel_margin) or not 0<=args.pixel_margin<=800:raise ValueError('Pixel margin must be 0..800')
    if args.dry_run is not None:
        from edu_arm import model
        kin,n,limits=model(args.urdf)
        initial=np.deg2rad([0,-60,60,0,0,0]);prep,report=plan(kin,head,initial,limits)
        target=pixel_target(calibration,args.dry_run,args.z_offset,args.pixel_margin)
        target=offset_grasp_target(target,args.grasp_offset_x_mm,args.grasp_offset_y_mm)
        commands=goto_plan(kin,head,prep[-1][2:],target,limits,sag_factor=sag_factor)
        print('Target EE nominal metres:',target[:3,3].tolist(),'sag Z mm:',sag_z(target[:3,3],sag_factor)*1000,'path steps:',len(commands),'No hardware opened.')
        return 0
    print('Real motion: initialize, restore head, prepare wrist. SPACE moves to selected pixel; Q/ESC homes.')
    if input('Type CONNECT to start hardware: ').strip()!='CONNECT':return 0
    probe=subprocess.run([sys.executable,'-c','import cv2; cv2.namedWindow("Display check"); cv2.waitKey(1); cv2.destroyAllWindows()'],
                         capture_output=True,text=True,timeout=10)
    if probe.returncode:raise RuntimeError('GUI unavailable; no devices connected. Use NoMachine. '+probe.stderr[-1000:])
    import cv2
    from camera import Camera
    from edu_arm import EduArm
    arm=cam=None;uv=[None];offset=args.z_offset; hover_target_current=None; adjustment=np.zeros(2); vertical_adjustment=0.; hover_z=None; step_m=.005; detected_at=0.; detection_meta=None; record_path=None
    window='D1 EDU click goto'
    live={'worker':None,'pool':None,'future':None,'detections':[],'stamp':0.,'click':None,'error':None,'sequence':0}
    def infer_frame(frame,stamp):
        ok,encoded=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,90])
        if not ok:raise RuntimeError('Cannot encode camera image')
        worker=live['worker']; request={'id':stamp,'jpeg':base64.b64encode(encoded).decode('ascii')}
        worker.stdin.write(json.dumps(request)+'\n');worker.stdin.flush()
        while True:
            line=worker.stdout.readline()
            if not line:raise RuntimeError('YOLO worker exited')
            if line.startswith('RESULT_JSON='):
                result=json.loads(line[len('RESULT_JSON='):])
                if result.get('error'):raise RuntimeError(result['error'])
                if result.get('id')!=stamp:raise RuntimeError('YOLO response mismatch')
                return result
    def click(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:
            live['click']=(x,y);print('Selected location:',x,y,flush=True)
    def display(message):
        image,_=cam.snapshot()
        now=time.monotonic()
        if live['future'] is not None and live['future'].done():
            try:
                result=live['future'].result();live['detections']=result['detections'];live['stamp']=result['id'];live['error']=None
            except Exception as e:live['error']=str(e);live['detections']=[];print('Live detection error:',e,flush=True)
            live['future']=None
        if live['worker'] is not None and live['future'] is None and live['error'] is None:
            live['future']=live['pool'].submit(infer_frame,image.copy(),now)
        age=now-live['stamp']
        if age<3:
            for d in live['detections']:
                pts=np.rint(d['corners_xy']).astype(np.int32)
                cv2.polylines(image,[pts],True,(0,255,0),2)
                center=tuple(int(round(v)) for v in d['center_xy'])
                cv2.circle(image,center,4,(0,0,255),-1)
                cv2.putText(image,f"{d['class_name']} {d['confidence']:.2f}",(max(0,int(pts[:,0].min())),max(60,int(pts[:,1].min())-4)),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
        cv2.putText(image,('YOLO waiting' if not live['stamp'] else f'YOLO age {age:.1f}s') if not live['error'] else 'YOLO ERROR: see terminal',(8,65),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
        cv2.polylines(image,[cv2.convexHull(np.asarray(calibration[2],np.int32))],True,(255,180,0),2)
        if uv[0] is not None:cv2.drawMarker(image,tuple(int(round(v)) for v in uv[0]),(0,255,0),cv2.MARKER_CROSS,20,1)
        cv2.putText(image,message,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
        cv2.putText(image,f'1/2/3 {step_m*1000:g}mm | WASD XY | R up F down | P save | Q home',
                    (8,44),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
        cv2.imshow(window,image)
        return cv2.waitKey(20)&0xff
    def update(message):
        key=display(message)
        if key in (27,ord('q')) or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
            raise MotionCancelled('Cancelled; homing and closing')
    try:
        cam=Camera(args.camera);cv2.namedWindow(window);cv2.setMouseCallback(window,click)
        arm=EduArm(args.urdf,args.device);arm.initialize_example2()
        q,_=arm.state();q[:2]=head
        arm.dispatch(q,timeout=30.0);arm.head=head.copy();arm.settled()
        # Initialization uses Example2 arrival tolerance; poll real feedback
        # until the calibrated view is inside 1deg instead of checking once.
        arm.wait_head(head)
        arm.prepare_original(update=lambda i,n:update(f'Preparing {i}/{n}'))
        # Restore exact saved wrist direction, which may include manual fine tuning.
        q,T=arm.settled();T[:3,:3]=Rotation.from_euler('xyz',meta['ee_rpy_rad']).as_matrix()
        alignment=goto_plan(arm.kin,arm.head,q[2:],T,arm.limits)
        execute(arm,alignment,update);arm.lock_head()
        if np.max(np.abs(np.rad2deg(arm.head-head)))>1.0:
            raise RuntimeError('Camera head drifted from saved calibration view; refusing click test')
        worker=[os.environ.get('D1_YOLO_PYTHON') or sys.executable,'-B',str(Path(__file__).resolve().parent/'yolo_worker/yolo_stream_worker.py')]
        live['worker']=subprocess.Popen(worker,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,bufsize=1)
        live['pool']=ThreadPoolExecutor(max_workers=1)
        print('Ready. Press D to detect a single red cube, inspect cross, then SPACE to hover. W/S/A/D adjust after hover. Q homes. No hand/CAN commands.')
        while True:
            key=display('D detect red | SPACE hover | Q home')
            if key in (27,ord('q')) or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:break
            if key in (ord('1'),ord('2'),ord('3')):
                step_m={ord('1'):.002,ord('2'):.005,ord('3'):.010}[key]
                print(f'Step set to {step_m*1000:g}mm',flush=True);continue
            if key==ord('p'):
                if hover_target_current is None:
                    print('No completed hover; nothing to save',flush=True);continue
                try:
                    folder=Path.home()/'yolo_obb_demo'/'grasp_offsets';folder.mkdir(parents=True,exist_ok=True)
                    dest=folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                    payload={'calibration_sha256':hashlib.sha256(args.calib.read_bytes()).hexdigest(),'detection':detection_meta,'detection_height_assumption_mm':25,'hover_above_reference_plane_mm':offset*1000,'gravity_sag_factor_per_m2':sag_factor,'initial_grasp_offset_w_mm':args.grasp_offset_x_mm,'initial_grasp_offset_a_mm':args.grasp_offset_y_mm,'base_xy_adjustment_mm':(adjustment*1000).tolist(),'base_z_adjustment_mm':vertical_adjustment*1000,'saved_local':datetime.now().astimezone().isoformat(),'note':'Operator alignment adjustment; not independently verified grasp center.'}
                    with dest.open('x',encoding='utf-8') as out:json.dump(payload,out,ensure_ascii=False,indent=2)
                    print('SAVED XY offset mm:',(adjustment*1000).tolist(),'Z offset mm:',vertical_adjustment*1000,'file:',dest,flush=True)
                except OSError as e:print('SAVE FAILED:',e,flush=True)
                continue
            if key==ord('d') and hover_target_current is None:
                uv[0]=None;detection_meta=None;detected_at=0.
                try:
                    q,_=arm.settled()
                    if np.max(np.abs(q[:2]-head))>np.deg2rad(1):raise ValueError('Head differs from calibration by over 1 degree')
                    if live['error'] or time.monotonic()-live['stamp']>3:raise ValueError('No fresh YOLO result; wait for live boxes')
                    red=[d for d in live['detections'] if d['class_name']=='red_cube']
                    if len(red)==1:selected=red[0]
                    else:
                        if live['click'] is None:raise ValueError(f'Found {len(red)} red cubes: click desired red box then press D')
                        point=tuple(map(float,live['click']))
                        matches=[d for d in red if cv2.pointPolygonTest(np.asarray(d['corners_xy'],np.float32),point,False)>=0]
                        if len(matches)!=1:raise ValueError('Click inside exactly one red box, then press D')
                        selected=matches[0]
                    detection_meta=selected;uv[0]=tuple(selected['center_xy']);detected_at=live['stamp'];live['click']=None
                    print('Selected red cube at',uv[0],'; inspect cross and press SPACE within 30s; keep block fixed',flush=True)
                except ValueError as e:print('Detection rejected:',e,flush=True)
                continue
            if key in (ord('R'),ord('F')):
                key=ord(chr(key).lower())
            if key in (ord('r'),ord('f')):
                lift_check=args.lift_check and key==ord('r')
                if lift_check:
                    print('R received',flush=True)
                if hover_target_current is None:
                    print('First hover and align above the block.');continue
                step=vertical_step(key, step_m)
                try:
                    q,actual=arm.settled()
                    candidate=jog_target(actual,(0.,0.,step),sag_factor=sag_factor)
                    solved,_,_=solve_local(arm.kin,arm.head,q[2:],candidate,arm.limits)
                    if np.max(np.abs(solved-q[2:]))>np.deg2rad(10):raise ValueError('Joint jump exceeds 10deg')
                    verified=arm.kin.ee_in_base(arm.head,solved)
                    if np.linalg.norm(verified[:3,3]-candidate[:3,3])>.003:raise ValueError('FK error exceeds 3mm')
                    commands=[np.r_[arm.head,solved]]
                except ValueError as e:
                    print('Vertical adjustment rejected before movement:',e);continue
                try:
                    execute(arm,commands,update)
                except MotionCancelled:
                    raise
                except (RuntimeError,ValueError,OSError) as e:
                    print('Move interrupted:',e,flush=True)
                    continue
                vertical_adjustment=candidate[2,3]-hover_z;hover_target_current=candidate
                if lift_check:
                    time.sleep(.5)
                    try:
                        q_early,_=arm.state()
                        early=arm.pose(q_early)
                        time.sleep(1.0)
                        q_late,_=arm.state()
                        late=arm.pose(q_late)
                        print(lift_report(actual,candidate,verified,late)
                              +f' early_mm={(early[2,3]-actual[2,3])*1000:+.2f}',flush=True)
                        print(lift_joint_report(q,commands[-1],q_late),flush=True)
                    except (RuntimeError,ValueError,OSError) as e:
                        print('Lift reading unavailable:',e,flush=True)
                continue
            if key in (ord('w'),ord('s'),ord('a'),ord('d')):
                if hover_target_current is None:
                    print('First select and execute a hover target.'); continue
                step={ord('w'):(step_m,0.),ord('s'):(-step_m,0.),ord('a'):(0.,step_m),ord('d'):(0.,-step_m)}[key]
                new_adjustment=adjustment+np.asarray(step)
                try:
                    q,actual=arm.settled()
                    candidate=jog_target(actual,(*step,0.),sag_factor=sag_factor)
                    solved,_,_=solve_local(arm.kin,arm.head,q[2:],candidate,arm.limits)
                    if np.max(np.abs(solved-q[2:]))>np.deg2rad(10): raise ValueError('Adjustment joint jump exceeds 10deg')
                    verified=arm.kin.ee_in_base(arm.head,solved)
                    if np.linalg.norm(verified[:3,3]-candidate[:3,3])>.003: raise ValueError('Adjustment FK error exceeds 3mm')
                    commands=[np.r_[arm.head,solved]]
                except ValueError as e:
                    print('Adjustment rejected before movement:',e); continue
                try:
                    execute(arm,commands,update)
                except MotionCancelled:
                    raise
                except (RuntimeError,ValueError,OSError) as e:
                    print('Move interrupted:',e,flush=True)
                    continue
                hover_target_current=candidate;adjustment=new_adjustment
                continue
            if key in (ord('z'),ord('x')) and hover_target_current is None:
                offset=float(np.clip(offset+(.01 if key==ord('z') else -.01),.02,.15))
                print('Hover offset:',offset,'m; press SPACE to apply')
            if key==32 and uv[0] is not None and hover_target_current is None:
                if time.monotonic()-detected_at>30:
                    uv[0]=None;print('Detection expired; press D again');continue
                try:
                    q_current,_=arm.state()
                    camera_T=np.asarray(arm.kin.camera_in_base(q_current[:2],q_current[2:]),float)
                    optical=camera_T[:3,3]+camera_T[:3,:3]@np.array([.068,.009,-.015])
                    mapped=map_pixel(calibration,uv[0],optical,25.,[0.,0.,0.])
                    xy=np.asarray(mapped['reference_equivalent_xy_m'])
                    h=np.linalg.inv(calibration[0])@np.r_[xy,1.]
                    if not np.isfinite(h).all() or abs(h[2])<1e-10:raise ValueError('Invalid corrected image coordinate')
                    corrected=h[:2]/h[2]
                    target=pixel_target(calibration,corrected,offset,0.)
                    original_xyz=target[:3,3].copy();target=offset_grasp_target(target,args.grasp_offset_x_mm,args.grasp_offset_y_mm)
                    print('Detected reference EE XYZ:',original_xyz.tolist(),'offset EE XYZ:',target[:3,3].tolist(),flush=True)
                    print('Assumed detection height 25mm; corrected pixel:',corrected.tolist())
                    if not inside(calibration[2],uv[0]):
                        print('Extrapolated target: click outside sampled hull; calibration accuracy is unverified here')
                    q,_=arm.settled()
                    commands=goto_plan(arm.kin,arm.head,q[2:],target,arm.limits,sag_factor=sag_factor)
                    print('Pixel',uv[0],'nominal EE metres',target[:3,3].tolist(),'sag Z mm',round(sag_z(target[:3,3],sag_factor)*1000,3),'steps',len(commands))
                except ValueError as e:
                    print('Rejected before movement:',e);continue
                execute(arm,commands,update)
                q,actual=arm.settled()
                hover_target_current=target.copy();adjustment[:]=0.;vertical_adjustment=0.
                hover_z=float(actual[2,3])
                print('Hover ready. WASD: XY, R/F: up/down, P: save.',flush=True)
                print('Press P to save the current adjustment once aligned.',flush=True)
                print('Reached EE metres:',actual[:3,3].tolist(),'; check real finger alignment, not just image overlap')
    finally:
        try:
            if arm is not None:arm.close()
        finally:
            if live['worker'] is not None:live['worker'].terminate()
            if live['pool'] is not None:live['pool'].shutdown(wait=False)
            if cam is not None:cam.close()
            cv2.destroyAllWindows()
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,RuntimeError,OSError,subprocess.TimeoutExpired) as e:
        print('Error:',e,file=sys.stderr);raise SystemExit(1)
