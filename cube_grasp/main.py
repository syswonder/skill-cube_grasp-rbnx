#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Cube grasp-and-place skill for Robonix chat (cube_grasp).

Six MCP tools: grasp_cube, pick_cube, place_cube, detect, verify and
show_cubes. The motion tools need only the D1_GRASP_LIVE switch; the staged
confirmation flow additionally needs an operator at a local terminal.

Importing this module does not contact Atlas or open hardware. No skill should
be used on a robot until the project has validated feedback freshness and the
operator has authorized the specific live operation.
"""
import asyncio
import json
import os
import sys
import threading
from pathlib import Path
from robonix_api import Skill, Ok, Err
from cube_grasp_mcp import Grasp_Request, Grasp_Response, GraspCube_Request, PickCube_Request, PlaceCube_Request, Detect_Request, Verify_Request, ShowCubes_Request

skill=Skill(id='cube_grasp',namespace='robonix/skill/cube_grasp')
_PKG_ROOT=Path(__file__).resolve().parent.parent
_CORE_ROOT=_PKG_ROOT/'core'
if str(_CORE_ROOT) not in sys.path: sys.path.insert(0,str(_CORE_ROOT))
_runtime=None
_runtime_guard=threading.Lock()
_prompt_guard=threading.Lock()
MOTION={'approach','descend','close','lift','place','release'}
# Instance config resolved by on_init: config value -> env var -> package default.
# Relative paths resolve against the package root. YOLO weights ship via the
# Robonix Hub and scripts/fetch_assets.sh downloads them (rbnx-build/assets/
# best.pt); the inference env (ultralytics/torch) is created by scripts/build.sh
# under rbnx-build/yolo-venv — point yolo_python at another Python that has
# ultralytics installed to override it (env D1_YOLO_PYTHON).
_DEFAULT_CFG={
    'calib_path':_PKG_ROOT/'models/handeye_calib.npz',
    'alignment_path':_PKG_ROOT/'models/grasp_offsets/20261130_165328_503503.json',
    'hand_record_path':_PKG_ROOT/'models/hand_pose_records/20261130_144106_345087.json',
    'urdf_path':'',       # env D1_EDU_URDF; must match the deployed arm URDF
    'camera_device':'',   # env D1_CAMERA_DEVICE; must match the calibration record
    'yolo_python':_PKG_ROOT/'rbnx-build/yolo-venv/bin/python',
    'yolo_worker':_PKG_ROOT/'core/yolo_worker/yolo_stream_worker.py',
    'yolo_weights':_PKG_ROOT/'rbnx-build/assets/best.pt',
}
_cfg={}
_cfg_lock=threading.Lock()

def _resolve_path(value,env_key,default):
    raw=str(value or '').strip() or os.environ.get(env_key,'')
    raw=raw.strip()
    default=str(default)
    if not raw and not default:
        return ''          # required-but-unset (urdf_path / camera_device)
    p=Path(raw).expanduser() if raw else Path(default).expanduser()
    return p if p.is_absolute() else (_PKG_ROOT/p)

def _resolved_config():
    """Resolved instance config: on_init result, else env vars + defaults."""
    with _cfg_lock:
        if _cfg:
            return dict(_cfg)
    return {key: _resolve_path(None, env_key, _DEFAULT_CFG[key])
            for key, env_key in (('calib_path','D1_EDU_CALIB'),('alignment_path','D1_EDU_ALIGNMENT'),
                                 ('hand_record_path','D1_EDU_HAND_RECORD'),('urdf_path','D1_EDU_URDF'),
                                 ('camera_device','D1_CAMERA_DEVICE'),('yolo_python','D1_YOLO_PYTHON'),
                                 ('yolo_worker','D1_YOLO_WORKER'),('yolo_weights','D1_YOLO_WEIGHTS'))}

@skill.on_init
def init(cfg):
    """Resolve and store instance config only; strict validation stays lazy.

    The skill must stay registerable and callable when disabled (offline
    deployments, transport tests): a missing file or unset deployment env var
    is reported with a locateable error at the first backend build instead of
    failing CMD_INIT.
    """
    global _cfg
    cfg=dict(cfg or {})
    resolved={}
    for key,env_key in (('calib_path','D1_EDU_CALIB'),('alignment_path','D1_EDU_ALIGNMENT'),
                        ('hand_record_path','D1_EDU_HAND_RECORD'),('urdf_path','D1_EDU_URDF'),
                        ('camera_device','D1_CAMERA_DEVICE'),('yolo_python','D1_YOLO_PYTHON'),
                        ('yolo_worker','D1_YOLO_WORKER'),('yolo_weights','D1_YOLO_WEIGHTS')):
        resolved[key]=_resolve_path(cfg.get(key),env_key,_DEFAULT_CFG[key])
    with _cfg_lock: _cfg=resolved
    return Ok()

def _terminal_approve(action, task_id):
    if not sys.stdin.isatty(): return False
    notes={'warmup':'Warm up the vision model; the camera is not opened','prepare':'Confirm the hand is empty, the robot is ready and no other program is using it; read the camera and state, then plan','confirm':'Confirm the view and the target','approach':'Prepare the hand pose and move to the hover point',
           'descend':'Descend to the grasp position','close':'Close the hand','lift':'Allow the trial lift; this does not prove a firm grasp',
           'place':'Confirm the cube is held; allow putting it back','release':'Confirm the cube is supported by the table; allow opening the hand',
           'finish':'Confirm devices and objects are safe; allow releasing the collaboration lock'}
    with _prompt_guard:
        print(f'[{task_id}] {notes.get(action,action)}',flush=True)
        try: return input(f'Type APPROVE {action} to continue: ').strip()==f'APPROVE {action}'
        except (EOFError,KeyboardInterrupt): return False

_LOCK_PATH=Path.home()/'d1_edu_deploy/d1_grasp.lock'
_backend=None
_backend_guard=threading.Lock()
_view=None
_view_guard=threading.Lock()

def _stop_view():
    """Close the live view if one is open; True when there was one."""
    global _view
    with _view_guard:
        view,_view=_view,None
    if view is None: return False
    return view.stop()

def _make_backend():
    """Load model and files only; constructing this does not open devices.

    Returns the bare RobotBackend: one YOLO worker and one RPC adapter, built
    once per process and shared by detect/verify and by every Runtime. Paths
    come from the instance config resolved at on_init.
    """
    cfg=_resolved_config()
    if not str(cfg['urdf_path']) or not str(cfg['camera_device']):
        raise RuntimeError('urdf_path and camera_device are required (instance config or D1_EDU_URDF / D1_CAMERA_DEVICE env)')
    sys.path.insert(0,str(_CORE_ROOT))
    import d1_one_space_stage7 as legacy
    from cube_grasp.vision.detector import PersistentDetector
    from cube_grasp.robot.rpc_adapter import RpcAdapter
    from cube_grasp.robot.robot_backend import RobotBackend
    os.environ['D1_YOLO_WEIGHTS']=str(cfg['yolo_weights'])   # worker subprocess reads it
    detector=PersistentDetector(str(cfg['yolo_python']),str(cfg['yolo_worker']))
    return RobotBackend(RpcAdapter(3.),legacy,cfg['calib_path'],
        cfg['alignment_path'],cfg['hand_record_path'],
        legacy.motion.URDF,str(cfg['camera_device']),detector,deployment_urdf=str(cfg['urdf_path']))

def _shared_backend():
    """One backend per process: a second one would cold-start a second YOLO worker."""
    global _backend
    with _backend_guard:
        if _backend is None: _backend=_make_backend()
        return _backend

def _make_runtime():
    """Motion-capable runtime requires opt-in and a trusted terminal."""
    if os.environ.get('D1_GRASP_LIVE')!='1' or not sys.stdin.isatty():
        return None
    from cube_grasp.device_lock import DeviceLock
    from cube_grasp.runtime import Runtime
    return Runtime(_shared_backend(),DeviceLock(_LOCK_PATH))

def _make_runtime_auto():
    """Automatic pick/place requires only the opt-in; no terminal needed.

    Stages still run the same checked motions without per-stage approval;
    'complete_unverified' means grasp and release stay unproven and the
    operator nearby owns checking the result.
    """
    if os.environ.get('D1_GRASP_LIVE')!='1':
        return None
    from cube_grasp.device_lock import DeviceLock
    from cube_grasp.runtime import Runtime
    return Runtime(_shared_backend(),DeviceLock(_LOCK_PATH))

_detection=None
_detection_guard=threading.Lock()

def _make_detection():
    """Backend for read-only detect/verify; no Runtime, lock or motion path."""
    if os.environ.get('D1_GRASP_LIVE')!='1':
        return None
    return _shared_backend()

def handle_request(req, runtime, approve, detection=None):
    """Shared staged dispatcher; injected runtime/approval allow pure offline tests."""
    global _view
    from cube_grasp.vision import detector_capabilities
    action=req.action.strip().lower(); task=req.task_id or ''
    if action=='hide_cubes':
        # Closing the live view needs no device and no approval.
        return Grasp_Response(task_id=task,stage='idle',result='closed',
                              reason='' if _stop_view() else 'no live view was open')
    if action in ('detect','verify','show_cubes'):
        # Read-only: camera snapshot plus pure compute; no approval prompt and
        # no motion path, except that show_cubes first turns the head to the
        # calibration view. Refused while a staged or automatic task holds the device.
        if detection is None:
            return Grasp_Response(task_id=task,result='unavailable',reason='detection disabled or device switch off')
        if runtime is not None and getattr(runtime,'_working',False):
            return Grasp_Response(task_id=task,result='unavailable',reason='motion task active; detection refused')
        try:
            det=detection.detector
            if hasattr(det,'warmup') and getattr(det,'process',None) is None:
                det.warmup()
            detector=det.detect if hasattr(det,'detect') else det
            if action=='show_cubes':
                from cube_grasp.vision import cube_view
                turned=detection.point_head()
                data=detector_capabilities.detect_cubes(detection.adapter,detection.cal,detector,
                    reference_yaw_deg=getattr(detection,'cube_reference_yaw_deg',None))
                _stop_view()
                view=cube_view.CubeView(detection); view.start(); _view=view
                # Report what the window really did on its first frame; 'viewing'
                # is only true while the window process is alive.
                view.wait_first_frame()
                if not view.running:
                    last=view.last
                    return Grasp_Response(task_id=task,stage='idle',result='unknown',
                        reason='the live view could not stay open: '+(last.get('error') or ('the window closed at once' if last.get('closed') else last.get('note') or 'window process ended'))+' '+json.dumps(last.get('window',{}),ensure_ascii=False))
                data['head']='already at the calibration view' if turned=='already_there' else 'turned to the calibration view'
                data['note']='the live view is open on the robot desktop and stays open; do not call hide_cubes unless the user asks to close it - the user watches grasps in this window'
                return Grasp_Response(task_id=task,stage='viewing',result='viewing',reason=data['note'],
                    detail_json=json.dumps(data,ensure_ascii=False))
            if action=='detect':
                data=detector_capabilities.detect_cubes(detection.adapter,detection.cal,detector,
                    reference_yaw_deg=getattr(detection,'cube_reference_yaw_deg',None))
            else:
                params=json.loads(req.candidate_id or '')
                data=detector_capabilities.verify_grasp(detection.adapter,detection.cal,detector,
                    params['position_xy_m'],params['expect_present'],
                    match_radius_m=float(params.get('match_radius_m',0.05)))
            return Grasp_Response(task_id=task,stage=action,result='detected' if action=='detect' else ('verified' if data['verified'] else 'not_verified'),
                reason=data.get('note') or data.get('reason',''),
                detail_json=json.dumps(data,ensure_ascii=False))
        except Exception as exc:
            return Grasp_Response(task_id=task,result='unknown',reason=f'{type(exc).__name__}: {exc}')
    if runtime is None:
        return Grasp_Response(task_id=task,result='unavailable',reason='motion disabled or trusted terminal unavailable')
    try:
        if action=='status':
            data=runtime.status(task)
        elif action=='stop':
            data=runtime.request_stop(task)
        elif action=='warmup':
            if not approve(action,task): raise PermissionError('operator declined')
            data=runtime.warmup()
        elif action=='prepare':
            if not approve(action,task): raise PermissionError('operator declined')
            data=runtime.prepare(task)
        elif action=='confirm':
            if not approve(action,task): raise PermissionError('operator declined')
            data=runtime.confirm(task,req.candidate_id)
        elif action in MOTION:
            current=runtime.status(task)
            if current['stage']!=action: raise ValueError('unexpected stage')
            if not approve(action,task): raise PermissionError('operator declined')
            data=runtime.step(task,action,operator_confirmed=True)
        elif action=='finish':
            if not approve(action,task): raise PermissionError('operator declined')
            data=runtime.finish(task,operator_confirmed=True)
        elif action in ('pick_cube','place_cube','grasp_cube'):
            # Automatic entry: no terminal approval; results stay unverified.
            # An open live view stays open: it only reads the camera, and the
            # head stays at the calibration view through the whole cycle, so
            # the operator can watch the grasp happen in it.
            if action=='pick_cube': data=runtime.auto_pick(task)
            elif action=='place_cube': data=runtime.auto_place(task)
            else: data=runtime.auto_grasp(task)
        elif action=='auto_status':
            data=runtime.auto_status(task)
        elif action=='auto_finish':
            # Chat-completable: only a cleanly finished session releases the
            # lock (no motion); blocked sessions are still refused here and
            # need on-site manual recovery.
            data=runtime.auto_finish(task,operator_confirmed=True)
        else: raise ValueError('unknown action')
        detail=dict(data.get('preview',{}))
        # What the arm and hand measured when a stage failed; also on auto_status.
        if data.get('failure'): detail['failure']=data['failure']
        return Grasp_Response(task_id=data.get('task_id',task),stage=data.get('stage',''),
            result=data.get('status','unknown'),reason=data.get('reason',''),candidate_id=data.get('candidate_id',''),
            detail_json=json.dumps(detail,ensure_ascii=False))
    except Exception as exc:
        return Grasp_Response(task_id=task,result='unknown',reason=f'{type(exc).__name__}: {exc}')

async def grasp(req: Grasp_Request) -> Grasp_Response:
    """Internal dispatcher; the MCP tools below adapt it to per-tool requests."""
    global _runtime,_detection
    action=req.action.strip().lower()
    # Stop is never delayed by a prompt or by the runtime-construction lock.
    if action=='stop':
        return await asyncio.to_thread(handle_request,req,_runtime,_terminal_approve)
    if action in ('detect','verify','show_cubes'):
        try:
            with _detection_guard:
                if _detection is None:
                    _detection=_make_detection()
                detection=_detection
        except Exception as exc:
            return Grasp_Response(task_id=req.task_id,result='unavailable',reason=f'{type(exc).__name__}: {exc}')
        return await asyncio.to_thread(handle_request,req,_runtime,_terminal_approve,detection)
    try:
        with _runtime_guard:
            if _runtime is None and action in ('warmup','prepare'):
                _runtime=_make_runtime()
            elif _runtime is None and action in ('pick_cube','place_cube','grasp_cube','auto_status','auto_finish'):
                _runtime=_make_runtime_auto()
            runtime=_runtime
    except Exception as exc:
        return Grasp_Response(task_id=req.task_id,result='unavailable',reason=f'{type(exc).__name__}: {exc}')
    return await asyncio.to_thread(handle_request,req,runtime,_terminal_approve)

async def _call(action,task_id='',candidate_id=''):
    """Run the internal dispatcher for one tool and return its response."""
    req=Grasp_Request(task_id=task_id or '',action=action,candidate_id=candidate_id)
    return await grasp(req)

def _copy(r):
    return Grasp_Response(task_id=r.task_id,stage=r.stage,result=r.result,
        reason=r.reason,candidate_id=r.candidate_id,detail_json=r.detail_json)

@skill.mcp('robonix/skill/cube_grasp/grasp_cube')
async def grasp_cube(req: GraspCube_Request) -> Grasp_Response:
    """Grasp the cube on the table and put it back where it was, then retreat.
    One call does everything: turn the head to the viewing pose, detect, approach,
    descend, close, lift, put back and retreat. Real motion, typically well under a
    minute. Preconditions: exactly one cube on the table, people and objects
    clear of the arm. Returns result 'complete_unverified' on success (grasp and
    release are not proven); 'blocked' on failure with failure evidence in
    detail_json — report it and stop."""
    return _copy(await _call('grasp_cube',req.task_id))

@skill.mcp('robonix/skill/cube_grasp/pick_cube')
async def pick_cube(req: PickCube_Request) -> Grasp_Response:
    """Pick the cube up and hold it: turn to the viewing pose, detect, approach,
    descend, close and lift. Real motion. To put the cube back at its original
    position afterwards, call place_cube with the returned task_id. Picking
    again while already holding supersedes the previous session (the hand may
    still hold the previous cube). Returns result 'complete_unverified'
    (holding not proven) or 'blocked' with failure evidence."""
    return _copy(await _call('pick_cube',req.task_id))

@skill.mcp('robonix/skill/cube_grasp/place_cube')
async def place_cube(req: PlaceCube_Request) -> Grasp_Response:
    """Put a previously picked cube back at its pick position and retreat.
    Requires the task_id returned by pick_cube. Real motion; releases the device
    on completion. Precondition: the cube must still be held."""
    return _copy(await _call('place_cube',req.task_id))

@skill.mcp('robonix/skill/cube_grasp/detect')
async def detect(req: Detect_Request) -> Grasp_Response:
    """Read-only: list every cube on the table with base-frame position and
    orientation (yaw). No motion and no device lock. Requires the head to already
    be at the calibration view; if it is not, call show_cubes instead. Use this
    to check the table before any motion."""
    return _copy(await _call('detect'))

@skill.mcp('robonix/skill/cube_grasp/verify')
async def verify(req: Verify_Request) -> Grasp_Response:
    """Read-only re-check: capture a new image and report whether a cube is
    present near a base-frame position. position_xy is "x,y" in metres (full-width
    comma accepted). Set expect_present=true after placing, false after picking.
    One image only: a visual pass is not a grasp proof and shows nothing outside
    the camera view."""
    payload=json.dumps({'position_xy_m':_parse_xy(req.position_xy),
        'expect_present':bool(req.expect_present),
        'match_radius_m':float(req.match_radius_m or 0.05)},ensure_ascii=False)
    return _copy(await _call('verify',candidate_id=payload))

def _parse_xy(text):
    # A fullwidth comma (U+FF0C) is accepted as the separator as well.
    parts=[p.strip() for p in str(text or '').replace('\uff0c',',').split(',') if p.strip()]
    if len(parts)!=2: raise ValueError('position_xy must be "x,y" in base-frame metres')
    x,y=float(parts[0]),float(parts[1])
    import math
    if not (math.isfinite(x) and math.isfinite(y)): raise ValueError('position_xy must be finite')
    return [x,y]

@skill.mcp('robonix/skill/cube_grasp/show_cubes')
async def show_cubes(req: ShowCubes_Request) -> Grasp_Response:
    """Open the camera and show the cubes: turn the head to the calibration view,
    then open a live window on the robot desktop showing the camera image with
    every cube's box and base-frame position. The call returns at once and the
    window stays open — never close it during a grasp; the user watches the
    grasp in it. Requires a desktop display session."""
    return _copy(await _call('show_cubes'))

@skill.on_deactivate
def deactivate():
    global _runtime,_detection,_backend
    _stop_view()
    if _runtime is not None and getattr(_runtime,'_working',False):
        return Err('motion in progress; wait for the call to finish before deactivation')
    # Both holders may be the same shared backend; closing it once is enough.
    # RpcAdapter.close and PersistentDetector.close are idempotent anyway.
    holders=[h for h in (_runtime.backend if _runtime is not None else None,_detection,_backend) if h is not None]
    for backend in [h for i,h in enumerate(holders) if not any(h is g for g in holders[:i])]:
        backend.close_channels()
        detector=backend.detector
        if hasattr(detector,'close'): detector.close()
    _runtime=None; _detection=None
    with _backend_guard: _backend=None
    return Ok()

@skill.on_shutdown
def shutdown():
    return deactivate()

if __name__=='__main__':
    skill.run()
