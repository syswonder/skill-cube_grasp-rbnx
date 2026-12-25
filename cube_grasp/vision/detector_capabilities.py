# SPDX-License-Identifier: MulanPSL-2.0
"""Read-only detection capabilities: camera snapshot plus pure compute.

detect_cubes reports every cube seen in the calibrated view with its
pixel, confidence and base-frame position on the calibrated table plane.
verify_grasp re-detects and reports whether a cube is present near a
queried position. Neither is proof of a secure grasp or of physical
absence outside the camera view; they only report what this image shows.
No motion, hand or tactile method is called.
"""
import time
import numpy as np

class DetectionError(ValueError): pass

def _head_at_calibration(adapter, calibration, max_age_s, clock):
    expected=np.asarray(calibration[-1]['head_rad'],dtype=float)
    reply=adapter.call('head_state')
    pos=np.asarray(reply.positions,dtype=float)
    stamp=float(reply.received_at_unix_s)
    if pos.shape!=(2,) or not np.isfinite(pos).all(): raise DetectionError('invalid head feedback')
    if not np.isfinite(stamp) or not 0<=clock()-stamp<=max_age_s: raise DetectionError('head read too old')
    if np.max(np.abs(pos-expected))>np.deg2rad(1.): raise DetectionError('head outside calibration view')
    return pos

def _snapshot_jpeg(adapter, max_age_s, clock):
    snap=adapter.call('snapshot').image
    if (snap.width,snap.height,snap.encoding)!=(640,480,'jpeg'): raise DetectionError('invalid image format')
    stamp=float(snap.header.stamp.sec)+float(snap.header.stamp.nanosec)*1e-9
    if not np.isfinite(stamp) or not 0<=clock()-stamp<=max_age_s: raise DetectionError('image too old')
    return bytes(snap.data),stamp

def _plane_calibration(calibration):
    H=np.asarray(calibration[0],dtype=float); plane=np.asarray(calibration[1],dtype=float)
    if H.shape!=(3,3) or not np.isfinite(H).all() or plane.shape!=(3,) or not np.isfinite(plane).all():
        raise DetectionError('invalid calibration')
    return H,plane

def _pixel_to_base(H,plane,pixel):
    import geometry
    xy=np.asarray(geometry.project(H,np.asarray([pixel],dtype=float)),dtype=float)[0]
    if not np.isfinite(xy).all(): raise DetectionError('non-finite projection')
    z=float(plane[0]*xy[0]+plane[1]*xy[1]+plane[2])
    position=np.array([float(xy[0]),float(xy[1]),z])
    if not np.isfinite(position).all(): raise DetectionError('non-finite position')
    return position

def cube_yaw_deg(H,corners):
    """Direction of a cube's edges in the base frame, degrees within [0, 90).
    A square top face repeats every 90 degrees, so this is the angle of its edges
    with the base X axis, not which corner is which."""
    import geometry,math
    try: corners=np.asarray(corners,dtype=float)
    except (TypeError,ValueError): raise DetectionError('invalid detection corners')
    if corners.shape!=(4,2) or not np.isfinite(corners).all(): raise DetectionError('invalid detection corners')
    pts=np.asarray(geometry.project(H,corners),dtype=float)
    if pts.shape!=(4,2) or not np.isfinite(pts).all(): raise DetectionError('invalid detection corners')
    angles=[math.degrees(math.atan2(d[1],d[0]))%90. for d in (pts[(i+1)%4]-pts[i] for i in range(4))]
    # Circular mean on the 90-degree period.
    return math.degrees(math.atan2(sum(math.sin(math.radians(4*a)) for a in angles),
                                   sum(math.cos(math.radians(4*a)) for a in angles))/4)%90.

def _observe(adapter,calibration,detector,*,max_age_s,clock,reference_yaw_deg):
    """One snapshot and its cubes: (jpeg bytes, result). The result's cubes
    still carry corners_xy, which detect_cubes removes for the caller."""
    age=float(max_age_s)
    if not np.isfinite(age) or age<=0: raise DetectionError('invalid age limit')
    if reference_yaw_deg is not None and not np.isfinite(reference_yaw_deg): raise DetectionError('invalid reference yaw')
    _head_at_calibration(adapter,calibration,age,clock)
    jpeg,stamp=_snapshot_jpeg(adapter,age,clock)
    detections=detector(jpeg)
    if not isinstance(detections,list): raise DetectionError('invalid detector response')
    H,plane=_plane_calibration(calibration)
    cubes=[]
    for item in detections:
        if not isinstance(item,dict) or item.get('class_name')!='red_cube': continue
        pixel=np.asarray(item.get('center_xy'),dtype=float)
        if pixel.shape!=(2,) or not np.isfinite(pixel).all() or not(0<=pixel[0]<640 and 0<=pixel[1]<480):
            raise DetectionError('invalid detection center')
        confidence=item.get('confidence')
        if not isinstance(confidence,(int,float)) or not np.isfinite(confidence): raise DetectionError('invalid detection confidence')
        position=_pixel_to_base(H,plane,pixel)
        cube={'pixel_xy':[float(pixel[0]),float(pixel[1])],
              'confidence':float(confidence),
              'position_xyz_m':position.tolist(),
              'z_source':'calibrated_table_plane'}
        if item.get('corners_xy') is not None:
            corners=np.asarray(item['corners_xy'],dtype=float)
            yaw=cube_yaw_deg(H,corners); cube['yaw_deg']=round(yaw,1); cube['corners_xy']=corners.tolist()
            if reference_yaw_deg is not None:
                cube['yaw_offset_deg']=round((yaw-reference_yaw_deg+45.)%90.-45.,1)
        cubes.append(cube)
    cubes.sort(key=lambda c:-c['confidence'])
    return jpeg,{'count':len(cubes),'cubes':cubes,'frame_time_unix_s':stamp,
                 'reference_yaw_deg':None if reference_yaw_deg is None else round(float(reference_yaw_deg),1),
                 'note':'visual detection on the calibrated plane; not a grasp or collision check'}

def detect_cubes(adapter,calibration,detector,*,max_age_s=20.,clock=time.time,reference_yaw_deg=None):
    """Return cube observations; empty list when none are seen.

    Positions are on the calibrated table plane from the saved homography
    and are extrapolation outside the calibration sample hull. z is the
    plane height at that XY, not the cube top; the grasp planner adds its
    own offsets. With corners from the detector each cube also reports
    yaw_deg (edge direction in the base frame) and, given the yaw of a cube
    the grasp was lined up on, yaw_offset_deg: how far this cube is turned
    from it, within (-45, 45].
    """
    _,result=_observe(adapter,calibration,detector,max_age_s=max_age_s,clock=clock,reference_yaw_deg=reference_yaw_deg)
    for cube in result['cubes']: cube.pop('corners_xy',None)
    return result

def point_head(adapter,calibration,*,max_age_s=20.,clock=time.time,turn_timeout_s=20.):
    """Turn the head to the calibration view unless it is already there.
    set_head blocks until the arm provider reports arrival; the angles are read
    back and must be within 1 degree, with one retry. Returns 'already_there'
    or 'turned'."""
    expected=np.asarray(calibration[-1]['head_rad'],dtype=float)
    if expected.shape!=(2,) or not np.isfinite(expected).all(): raise DetectionError('invalid saved head')
    def offset():
        reply=adapter.call('head_state'); pos=np.asarray(reply.positions,dtype=float)
        stamp=float(reply.received_at_unix_s)
        if pos.shape!=(2,) or not np.isfinite(pos).all(): raise DetectionError('invalid head feedback')
        if not np.isfinite(stamp) or not 0<=clock()-stamp<=max_age_s: raise DetectionError('head read too old')
        return float(np.max(np.abs(pos-expected)))
    if offset()<=np.deg2rad(.5): return 'already_there'
    for _ in range(2):
        adapter.call('set_head',yaw=float(expected[0]),pitch=float(expected[1]),timeout_s=turn_timeout_s)
        if offset()<=np.deg2rad(1.): return 'turned'
    raise DetectionError('head did not reach the calibration view within 1 deg')

def verify_grasp(adapter,calibration,detector,expected_xy_m,expect_present,*,match_radius_m=0.05,max_age_s=20.,clock=time.time):
    """Re-detect and report whether a cube sits near a queried XY.

    expect_present=True (after place): verified when some detected cube is
    within the radius. expect_present=False (after pick): verified when no
    detected cube is within the radius. This is a visual re-check only and
    is not proof that the hand still holds or ever held the object.
    """
    expected=np.asarray(expected_xy_m,dtype=float)
    if expected.shape!=(2,) or not np.isfinite(expected).all(): raise DetectionError('invalid query position')
    radius=float(match_radius_m)
    if not np.isfinite(radius) or not 0<radius<=0.5: raise DetectionError('invalid match radius')
    if not isinstance(expect_present,bool): raise DetectionError('expect_present must be boolean')
    result=detect_cubes(adapter,calibration,detector,max_age_s=max_age_s,clock=clock)
    distances=[float(np.linalg.norm(np.asarray(c['position_xyz_m'][:2])-expected)) for c in result['cubes']]
    nearest=min(distances) if distances else None
    inside=[d for d in distances if d<=radius]
    if expect_present: verified=len(inside)>0
    else: verified=len(inside)==0
    return {'verified':verified,'expect_present':expect_present,'query_xy_m':expected.tolist(),
            'match_radius_m':radius,'cubes_seen':result['count'],
            'nearest_distance_m':nearest,
            'reason':('visual re-check of one camera image; not a secure-grasp proof'
                      ' and says nothing about areas outside the camera view')}
