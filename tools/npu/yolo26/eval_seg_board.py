#!/usr/bin/env python3
"""Board-side YOLO26n-seg RKNN inference + CPU postprocess -> COCO detection JSON.

Matches Ultralytics segmentation postprocess: conf 0.001, class-aware NMS IoU 0.7,
max_det 300, mask logits = coeff @ proto upsampled bilinearly and thresholded at 0,
cropped to box and unpadded from the 640 letterbox.

Usage on RK3588:
  python3 eval_seg_board.py --model yolo26n-seg-rk3588.rknn \
      --images val2017 --list image_list.txt --out seg_results.json
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN

COCO_CAT_IDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
                27, 28, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51,
                52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 67, 70, 72, 73, 74, 75, 76, 77,
                78, 79, 80, 81, 82, 84, 85, 86, 87, 88, 89, 90]


def letterbox(img, imgsz):
    h, w = img.shape[:2]
    scale = min(imgsz / w, imgsz / h)
    new_w, new_h = round(w * scale), round(h * scale)
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    pad_l, pad_t = (imgsz - new_w) // 2, (imgsz - new_h) // 2
    canvas = np.full((imgsz, imgsz, 3), 114, dtype=np.uint8)
    canvas[pad_t:pad_t + new_h, pad_l:pad_l + new_w] = resized
    return canvas, (new_w, new_h, pad_l, pad_t)


def nms_class_aware(boxes, scores, classes, iou_thres):
    keep = []
    for c in np.unique(classes):
        idx = np.flatnonzero(classes == c)
        order = idx[np.argsort(-scores[idx])]
        while order.size:
            i = order[0]
            keep.append(int(i))
            if order.size == 1:
                break
            rest = order[1:]
            xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
            yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
            xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
            yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            ai = max(0.0, (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1]))
            ar = np.maximum(0.0, (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1]))
            iou = inter / (ai + ar - inter + 1e-9)
            order = rest[iou <= iou_thres]
    return np.array(sorted(keep), dtype=np.int64)


def rle_encode(mask):
    flat = mask.ravel(order="F")
    if flat.size == 0:
        return [0]
    changes = np.flatnonzero(flat[1:] != flat[:-1]) + 1
    bounds = np.concatenate(([0], changes, [flat.size]))
    counts = np.diff(bounds)
    if flat[0]:
        counts = np.concatenate(([0], counts))
    return counts.astype(int).tolist()


def postprocess(outs, img_shape, lb, conf_thres=0.001, iou_thres=0.7, max_det=300):
    h, w = img_shape
    new_w, new_h, pad_l, pad_t = lb
    pred = outs[0].reshape(116, 8400).T  # (8400, 116)
    boxes_xywh = pred[:, :4]
    cls_scores = pred[:, 4:84]
    coeffs = pred[:, 84:116]
    conf = cls_scores.max(axis=1)
    cls_id = cls_scores.argmax(axis=1)
    sel = conf > conf_thres
    sel &= np.isfinite(boxes_xywh).all(axis=1) & np.isfinite(coeffs).all(axis=1)
    boxes_xywh = boxes_xywh[sel]
    conf = conf[sel]
    cls_id = cls_id[sel]
    coeffs = coeffs[sel]
    if conf.size == 0:
        return []
    if conf.size > 30000:
        top = np.argsort(-conf)[:30000]
        boxes_xywh, conf, cls_id, coeffs = boxes_xywh[top], conf[top], cls_id[top], coeffs[top]
    x1 = boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2
    y1 = boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2
    x2 = boxes_xywh[:, 0] + boxes_xywh[:, 2] / 2
    y2 = boxes_xywh[:, 1] + boxes_xywh[:, 3] / 2
    boxes = np.stack([x1, y1, x2, y2], axis=1)
    keep = nms_class_aware(boxes, conf, cls_id, iou_thres)
    if keep.size > max_det:
        keep = keep[np.argsort(-conf[keep])[:max_det]]
    boxes = boxes[keep]
    conf = conf[keep]
    cls_id = cls_id[keep]
    coeffs = coeffs[keep]
    proto = outs[1].reshape(32, 160, 160)
    proto_flat = proto.reshape(32, -1)
    dets = []
    for i in range(boxes.shape[0]):
        bx = boxes[i]
        # box in 640 input coords -> original image coords
        ox1 = (bx[0] - pad_l) * w / new_w
        oy1 = (bx[1] - pad_t) * h / new_h
        ox2 = (bx[2] - pad_l) * w / new_w
        oy2 = (bx[3] - pad_t) * h / new_h
        if ox2 <= 0 or oy2 <= 0 or ox1 >= w or oy1 >= h:
            continue
        ox1, oy1 = max(0.0, ox1), max(0.0, oy1)
        ox2, oy2 = min(float(w), ox2), min(float(h), oy2)
        if ox2 - ox1 < 1 or oy2 - oy1 < 1:
            continue
        logits = (coeffs[i] @ proto_flat).reshape(160, 160).astype(np.float32)
        logits = cv2.resize(logits, (640, 640), interpolation=cv2.INTER_LINEAR)
        logits = logits[pad_t:pad_t + new_h, pad_l:pad_l + new_w]
        logits = cv2.resize(logits, (w, h), interpolation=cv2.INTER_LINEAR)
        mask = logits > 0.0
        ix1, iy1 = int(np.floor(ox1)), int(np.floor(oy1))
        ix2, iy2 = int(np.ceil(ox2)), int(np.ceil(oy2))
        cropped = np.zeros_like(mask)
        cropped[iy1:iy2, ix1:ix2] = mask[iy1:iy2, ix1:ix2]
        ys, xs = np.nonzero(cropped)
        if ys.size == 0:
            continue
        bbox = [float(xs.min()), float(ys.min()), float(xs.max() - xs.min() + 1), float(ys.max() - ys.min() + 1)]
        dets.append({
            "image_id": None,
            "category_id": int(COCO_CAT_IDS[int(cls_id[i])]),
            "segmentation": {"size": [int(h), int(w)], "counts": rle_encode(cropped)},
            "bbox": bbox,
            "score": float(conf[i]),
        })
    return dets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--list", required=True, help="lines: filename image_id width height")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    rows = []
    with open(args.list) as fh:
        for line in fh:
            parts = line.strip().split()
            if len(parts) >= 4:
                rows.append((parts[0], int(parts[1]), int(parts[2]), int(parts[3])))
    if args.limit:
        rows = rows[:args.limit]
    rknn = RKNN(args.model)
    results = []
    for idx, (fname, image_id, w, h) in enumerate(rows):
        img = cv2.imread(os.path.join(args.images, fname))
        if img is None:
            print("missing", fname, file=sys.stderr)
            continue
        canvas, lb = letterbox(img, 640)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        outs = rknn.run(rgb.reshape(1, 640, 640, 3))
        dets = postprocess(outs, img.shape[:2], lb)
        for d in dets:
            d["image_id"] = image_id
        results.extend(dets)
        if (idx + 1) % 25 == 0:
            print(f"  {idx + 1}/{len(rows)} dets={len(results)}", flush=True)
    rknn.close()
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(results, fh)
    print(f"wrote {len(results)} detections -> {args.out}")


if __name__ == "__main__":
    main()
