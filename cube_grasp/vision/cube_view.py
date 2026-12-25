# SPDX-License-Identifier: MulanPSL-2.0
"""Live window on the robot's desktop: the head camera's image with every cube
outlined and its base-frame position. It only reads the camera; no motion.

The window runs in its own process (cube_view_window.py): this OpenCV build needs
its window loop on a main thread, which the skill cannot spare. Frames go to that
process as JSON lines on its stdin."""
import base64,json,os,subprocess,sys,tempfile,threading,time
from pathlib import Path
import cv2
import numpy as np
from cube_grasp.vision import detector_capabilities as dc

PANEL_W=330      # text panel right of the 640x480 image
TARGET_FPS=12.
MAX_FAILURES=5   # camera/RPC failures in a row before the view gives up

def render(image,result,note,fps):
    """Camera image on the left, a text panel on the right; cubes numbered the same in both."""
    canvas=np.zeros((image.shape[0],image.shape[1]+PANEL_W,3),np.uint8)
    canvas[:,:image.shape[1]]=image
    lines=['D1 cubes',f'{fps:4.1f} fps   {note}']
    for index,cube in enumerate(result['cubes']):
        corners=cube.get('corners_xy')
        if corners:
            points=np.rint(np.asarray(corners,dtype=float)).astype(np.int32)
            cv2.polylines(canvas,[points],True,(0,255,0),2,cv2.LINE_AA)
            cv2.putText(canvas,str(index+1),(int(points[:,0].min()),max(18,int(points[:,1].min())-5)),
                        cv2.FONT_HERSHEY_SIMPLEX,.7,(0,255,0),2,cv2.LINE_AA)
        x,y,z=cube['position_xyz_m']
        turned=cube.get('yaw_offset_deg')
        lines+=['',f"cube {index+1}  conf {cube['confidence']:.2f}",
                f"  base x {x:.3f}  y {y:.3f}  z {z:.3f} m",
                f"  pixel {cube['pixel_xy'][0]:.0f}, {cube['pixel_xy'][1]:.0f}   turned {turned} deg"]
    if not result['cubes']: lines+=['','no cube in view']
    lines+=['','close this window or press q to stop']
    for n,line in enumerate(lines):
        cv2.putText(canvas,line,(image.shape[1]+12,28+26*n),cv2.FONT_HERSHEY_SIMPLEX,.55,(235,235,235),1,cv2.LINE_AA)
    return canvas

class WindowProcess:
    """The window process. show() is False once it is gone; closing stdin ends it.
    Its stderr is kept so a caller can say why it ended."""
    def __init__(self,python=None):
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('no desktop display for the live view (DISPLAY is unset); start the deployment from a desktop terminal')
        self.output=tempfile.TemporaryFile()
        try:
            # Run as a module so the relative import of cube_view works; the
            # package root must be importable in the child's PYTHONPATH.
            pkg_root=str(Path(__file__).resolve().parents[2])
            env=dict(os.environ); env['PYTHONPATH']=pkg_root+(os.pathsep+env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
            self.process=subprocess.Popen([python or sys.executable,'-B','-m','cube_grasp.vision.cube_view_window'],
                                          stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=self.output,env=env)
        except BaseException:
            self.output.close(); raise
    @property
    def closed(self): return self.process.poll() is not None
    def show(self,record):
        try:
            self.process.stdin.write((json.dumps(record)+'\n').encode()); self.process.stdin.flush()
        except (BrokenPipeError,OSError): return False
        return not self.closed
    def report(self):
        """How the window ended; empty while it is running."""
        code=self.process.poll()
        if code is None: return {}
        self.output.seek(0); text=self.output.read().decode(errors='replace').strip()
        return {'exit_code':code,'output':text[-800:]}
    def close(self):
        if self.process.poll() is None:
            try: self.process.stdin.close()
            except OSError: pass
            try: self.process.wait(3.)
            except subprocess.TimeoutExpired: self.process.kill(); self.process.wait(3.)
        self.output.close()

class CubeView:
    """Refreshes the window from the camera until stop() or the window is closed.
    last says what the newest frame showed; it is what a caller reports."""
    def __init__(self,backend,window=None,*,clock=time.time,monotonic=time.monotonic,sleep=time.sleep,target_fps=TARGET_FPS):
        self.backend=backend; self.window_factory=window or WindowProcess
        self.clock=clock; self.monotonic=monotonic; self.sleep=sleep; self.target_fps=float(target_fps)
        self._stop=threading.Event(); self._guard=threading.Lock(); self._thread=None
        self.last={'running':False,'cubes':[],'note':'not started'}
    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()
    def start(self):
        if self.running: raise RuntimeError('view already running')
        window=self.window_factory()   # fails here when the desktop is unavailable
        self._stop.clear(); self.last={'running':True,'cubes':[],'note':'starting'}
        self._thread=threading.Thread(target=self._run,args=(window,),name='cube-view',daemon=True)
        self._thread.start()
    def stop(self,timeout_s=5.):
        self._stop.set()
        if self._thread is not None: self._thread.join(timeout_s)
        return not self.running
    def wait_first_frame(self,timeout_s=8.):
        """Block until the first frame was processed or the view stopped."""
        deadline=time.monotonic()+timeout_s
        while self.last['note']=='starting' and self.running and time.monotonic()<deadline: time.sleep(.05)
    def _publish(self,**fields):
        with self._guard: self.last.update(fields)
    def _run(self,window):
        failures=0
        detector=self.backend.detector; detector=detector.detect if hasattr(detector,'detect') else detector
        try:
            while not self._stop.is_set() and not window.closed:
                started=self.monotonic()
                try:
                    jpeg,result=dc._observe(self.backend.adapter,self.backend.cal,detector,
                        max_age_s=self.backend.image_age,clock=self.clock,
                        reference_yaw_deg=getattr(self.backend,'cube_reference_yaw_deg',None))
                    failures=0; note='ok'
                except dc.DetectionError as exc:
                    note=str(exc); jpeg=b''; result={'cubes':[]}   # e.g. the head was turned away
                except Exception as exc:
                    failures+=1; note=f'{type(exc).__name__}: {exc}'; jpeg=b''; result={'cubes':[]}
                cubes=[{k:v for k,v in c.items() if k!='corners_xy'} for c in result['cubes']]
                fps=round(1./max(self.monotonic()-started,1e-6),1)
                self._publish(cubes=cubes,note=note,fps=fps)
                if failures>=MAX_FAILURES: self._publish(error=note); break
                if not self._stop.is_set():
                    if not window.show({'jpeg':base64.b64encode(jpeg).decode(),'cubes':result['cubes'],'note':note,'fps':fps}):
                        self._publish(closed=True); break
                self.sleep(max(0.,1./self.target_fps-(self.monotonic()-started)))
        finally:
            ended=window.report() if hasattr(window,'report') else {}
            window.close()
            self._publish(running=False,window=ended)
