# SPDX-License-Identifier: MulanPSL-2.0
"""Single-image YOLO worker adapter; no camera or device control."""
import base64,json,subprocess

def detect_jpeg(data, python, worker, timeout_s=60.):
    if not isinstance(data,bytes) or not data: raise ValueError('empty image')
    payload=json.dumps({'id':1,'jpeg':base64.b64encode(data).decode('ascii')})+'\n'
    result=subprocess.run([str(python),'-B',str(worker)],input=payload,text=True,capture_output=True,timeout=timeout_s,check=True)
    rows=[line[len('RESULT_JSON='):] for line in result.stdout.splitlines() if line.startswith('RESULT_JSON=')]
    if len(rows)!=1: raise ValueError('detector returned no unique response')
    response=json.loads(rows[0])
    if response.get('id')!=1 or response.get('error') or not isinstance(response.get('detections'),list): raise ValueError('detector failed')
    return response['detections']

class PersistentDetector:
    """Single worker; warm with a synthetic frame before obtaining a camera image."""
    def __init__(self,python,worker):
        import threading
        self.python=str(python);self.worker=str(worker);self.process=None;self.buffer=b'';self.seq=0;self.lock=threading.Lock()
    def warmup(self):
        import cv2,numpy as np
        with self.lock:
            if self.process is not None and self.process.poll() is None: return
            self._close_unlocked()
            self.process=subprocess.Popen([self.python,'-B',self.worker],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
            ok,encoded=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))
            if not ok: self._close_unlocked();raise ValueError('cannot create warmup image')
            try:self._detect_unlocked(encoded.tobytes(),120.)
            except Exception:self._close_unlocked();raise
    def detect(self,data):
        with self.lock:
            if self.process is None or self.process.poll() is not None: raise RuntimeError('detector not warmed')
            try:return self._detect_unlocked(data,15.)
            except Exception:self._close_unlocked();raise
    def _detect_unlocked(self,data,timeout):
        import os,select,time
        if not isinstance(data,bytes) or not data: raise ValueError('empty image')
        self.seq+=1;seq=self.seq
        payload=json.dumps({'id':seq,'jpeg':base64.b64encode(data).decode('ascii')}).encode()+b'\n'
        self.process.stdin.write(payload);self.process.stdin.flush();deadline=time.monotonic()+timeout
        while True:
            while b'\n' in self.buffer:
                line,self.buffer=self.buffer.split(b'\n',1)
                if not line.startswith(b'RESULT_JSON='):continue
                response=json.loads(line[len(b'RESULT_JSON='):])
                if response.get('id')!=seq or response.get('error') or not isinstance(response.get('detections'),list): raise ValueError('detector failed')
                return response['detections']
            left=deadline-time.monotonic()
            if left<=0:raise TimeoutError('detector timeout')
            ready,_,_=select.select([self.process.stdout],[],[],left)
            if not ready:raise TimeoutError('detector timeout')
            chunk=os.read(self.process.stdout.fileno(),65536)
            if not chunk:raise RuntimeError('detector worker exited')
            self.buffer+=chunk
            if len(self.buffer)>8*1024*1024:raise ValueError('detector response too large')
    def _close_unlocked(self):
        p=self.process;self.process=None;self.buffer=b''
        if p is None:return
        if p.poll() is None:
            p.terminate()
            try:p.wait(timeout=2)
            except subprocess.TimeoutExpired:p.kill();p.wait(timeout=2)
        if p.stdin:p.stdin.close()
        if p.stdout:p.stdout.close()
    def close(self):
        with self.lock:self._close_unlocked()
