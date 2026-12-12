#!/usr/bin/env python3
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
        raise ValueError('模型未返回 OBB 结果，请检查模型类型')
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
    parser = argparse.ArgumentParser(description='离线图片/录像 YOLO OBB 检测（不访问相机）')
    parser.add_argument('source', type=Path, help='图片或录像文件')
    parser.add_argument('--model', type=Path, default=Path(__file__).resolve().parent.parent / 'best.pt')
    parser.add_argument('--output', type=Path, required=True, help='输出文件夹，必须不存在，避免覆盖')
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--device', default='0', help='默认 GPU 0；可指定 cpu')
    args = parser.parse_args()
    if not args.source.is_file() or args.source.suffix.lower() not in IMAGE_EXTS | VIDEO_EXTS:
        parser.error('source 必须是存在的图片或录像文件，不支持相机或网络地址')
    if not args.model.is_file():
        parser.error('模型文件不存在')
    if not math.isfinite(args.conf) or not 0 <= args.conf <= 1 or args.imgsz <= 0:
        parser.error('conf 应为 0–1，imgsz 应为正整数')
    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error('输出文件夹已存在，请指定新的文件夹')
    model = YOLO(str(args.model))
    if model.task != 'obb':
        raise ValueError(f'需要 OBB 模型，当前任务为 {model.task}')
    is_image = args.source.suffix.lower() in IMAGE_EXTS
    cap = None
    writer = None
    records = []
    try:
        if is_image:
            frame = cv2.imread(str(args.source))
            if frame is None:
                raise ValueError('图片读取失败')
            frames = [frame]
        else:
            cap = cv2.VideoCapture(str(args.source))
            if not cap.isOpened():
                raise ValueError('录像打开失败')
            fps = cap.get(cv2.CAP_PROP_FPS)
            if not math.isfinite(fps) or fps <= 0:
                raise ValueError('录像帧率无效')
            width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            writer = cv2.VideoWriter(str(args.output / 'annotated.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), fps, (width, height))
            if not writer.isOpened():
                raise ValueError('无法创建输出录像')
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
                    raise ValueError('图片保存失败')
            else:
                writer.write(frame)
        if not records:
            raise ValueError('录像没有可读取的帧')
        data = {'source': str(args.source.resolve()), 'model': str(args.model.resolve()), 'confidence_threshold': args.conf, 'image_size': args.imgsz, 'device': args.device, 'frames': records}
        (args.output / 'detections.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'完成：{len(records)} 帧，{sum(len(r["detections"]) for r in records)} 个检测；输出：{args.output.resolve()}')
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'错误：{exc}', file=sys.stderr)
        sys.exit(1)
