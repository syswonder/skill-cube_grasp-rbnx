#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Run a local OBB model on an image or a video file, never a camera."""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from ultralytics import YOLO

IMAGE_EXTS = {'.jpg', '.jpeg', '.png', '.bmp', '.webp', '.tif', '.tiff'}
VIDEO_EXTS = {'.mp4', '.avi', '.mov', '.mkv', '.m4v'}


def annotate(frame, result):
    boxes = result.obb
    detections = []
    if boxes is None:
        raise ValueError('The model returned no OBB result; check the model type')
    corners = boxes.xyxyxyxy.cpu().numpy()
    centers = boxes.xywhr.cpu().numpy()
    classes = boxes.cls.cpu().numpy()
    scores = boxes.conf.cpu().numpy()
    for pts, box, cls, conf in zip(corners, centers, classes, scores):
        x, y = float(box[0]), float(box[1])
        idx = int(cls)
        name = str(result.names[idx])
        p = np.rint(pts).astype(np.int32)
        center = (int(round(x)), int(round(y)))
        cv2.polylines(frame, [p], True, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.circle(frame, center, 4, (0, 0, 255), -1, cv2.LINE_AA)
        label = f'{name} {float(conf):.2f} ({x:.1f},{y:.1f})'
        cv2.putText(frame, label, (max(0, int(p[:, 0].min())), max(18, int(p[:, 1].min()) - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        detections.append({'class_id': idx, 'class_name': name, 'confidence': float(conf), 'center_xy': [x, y], 'corners_xy': pts.tolist()})
    return detections


def main():
    parser = argparse.ArgumentParser(description='Offline YOLO OBB detection on an image or a video file (no camera access)')
    parser.add_argument('source', type=Path, help='image or video file')
    parser.add_argument('--model', type=Path, default=Path(__file__).resolve().parent.parent / 'best.pt')
    parser.add_argument('--output', type=Path, required=True, help='output folder; it must not exist, so nothing is overwritten')
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--device', default='0', help='GPU 0 by default; cpu is accepted')
    args = parser.parse_args()
    if not args.source.is_file() or args.source.suffix.lower() not in IMAGE_EXTS | VIDEO_EXTS:
        parser.error('source must be an existing image or video file; cameras and network addresses are not supported')
    if not args.model.is_file():
        parser.error('model file does not exist')
    if not math.isfinite(args.conf) or not 0 <= args.conf <= 1 or args.imgsz <= 0:
        parser.error('conf must be 0-1 and imgsz must be a positive integer')
    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error('output folder already exists; choose a new folder')
    model = YOLO(str(args.model))
    if model.task != 'obb':
        raise ValueError(f'An OBB model is required; this model is {model.task}')
    is_image = args.source.suffix.lower() in IMAGE_EXTS
    cap = None
    writer = None
    records = []
    try:
        if is_image:
            frame = cv2.imread(str(args.source))
            if frame is None:
                raise ValueError('image could not be read')
            frames = [frame]
        else:
            cap = cv2.VideoCapture(str(args.source))
            if not cap.isOpened():
                raise ValueError('video could not be opened')
            fps = cap.get(cv2.CAP_PROP_FPS)
            if not math.isfinite(fps) or fps <= 0:
                raise ValueError('video frame rate is invalid')
            width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            writer = cv2.VideoWriter(str(args.output / 'annotated.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), fps, (width, height))
            if not writer.isOpened():
                raise ValueError('output video could not be created')
            def read_frames():
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        break
                    yield frame
            frames = read_frames()
        for i, frame in enumerate(frames):
            result = model.predict(source=frame, conf=args.conf, imgsz=args.imgsz, device=args.device, verbose=False)[0]
            detections = annotate(frame, result)
            records.append({'frame': i, 'detections': detections})
            if is_image:
                if not cv2.imwrite(str(args.output / 'annotated.png'), frame):
                    raise ValueError('image could not be saved')
            else:
                writer.write(frame)
        if not records:
            raise ValueError('the video has no readable frames')
        data = {'source': str(args.source.resolve()), 'model': str(args.model.resolve()), 'confidence_threshold': args.conf, 'image_size': args.imgsz, 'device': args.device, 'frames': records}
        (args.output / 'detections.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'Done: {len(records)} frames, {sum(len(r["detections"]) for r in records)} detections; output: {args.output.resolve()}')
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'Error: {exc}', file=sys.stderr)
        sys.exit(1)
