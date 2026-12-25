#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Line-based single-frame YOLO worker. No camera, robot, or CAN access.

Model path: env D1_YOLO_WEIGHTS, else <package>/rbnx-build/assets/best.pt
(downloaded by scripts/build.sh). Device: env D1_YOLO_DEVICE, else '0' (first
CUDA GPU).
"""
import base64,json,os,sys,time
from pathlib import Path
import cv2,numpy as np
from ultralytics import YOLO
from detect import annotate
_PKG_ROOT=Path(__file__).resolve().parents[2]
model=YOLO(os.environ.get('D1_YOLO_WEIGHTS') or str(_PKG_ROOT/'rbnx-build/assets/best.pt'))
if model.task!='obb':raise ValueError('Expected OBB model')
for line in sys.stdin:
 try:
  data=json.loads(line);start=time.monotonic()
  image=cv2.imdecode(np.frombuffer(base64.b64decode(data['jpeg']),dtype=np.uint8),cv2.IMREAD_COLOR)
  if image is None or image.shape[:2]!=(480,640):raise ValueError('Expected 640x480 left image')
  result=model.predict(image,conf=.25,imgsz=640,device=os.environ.get('D1_YOLO_DEVICE','0'),verbose=False)[0]
  detections=annotate(image,result)
  response={'id':data['id'],'detections':detections,'infer_ms':round((time.monotonic()-start)*1000,1)}
 except Exception as e:response={'id':data.get('id') if 'data' in locals() else None,'error':str(e)}
 print('RESULT_JSON='+json.dumps(response),flush=True)
