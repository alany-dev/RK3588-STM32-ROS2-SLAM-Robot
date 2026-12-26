#!/usr/bin/env python3
"""Board-side YOLO26 seg RKNN inference + CPU postprocess -> COCO detection JSON.

Generalised copy of eval_seg_board.py for the ticket-19 seg matrix (imgsz 640/512/480,
FP16 and pure-PTQ INT8).  Same postprocess as Ultralytics: conf 0.001, class-aware NMS
IoU 0.7, max_det 300, mask logits = coeff @ proto upsampled bilinearly and thresholded
at 0, cropped to the continuous detection box and unpadded from the letterbox.

Outputs are identified by size (116*anchors detections, 32*p*p prototypes) so both
detections-first and prototypes-first output orders are accepted.

Usage on RK3588:
  python3 seg_matrix_eval_seg_board.py --model M.rknn --images val2017 \
      --list subset/image_list.txt --imgsz 640 --out out.json [--start 0 --end 50] [--resume]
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


def split_outputs(outs, imgsz):
    """Accept both output contracts.

    2 outputs (FP16 L1):  detections [1,116,anchors], prototypes [1,32,p,p]
    4 outputs (INT8 L1 split): boxes [1,4,anchors], scores [1,80,anchors],
                               coeffs [1,32,anchors], prototypes [1,32,p,p]
    """
    anchors = (imgsz // 8) ** 2 + (imgsz // 16) ** 2 + (imgsz // 32) ** 2
    proto = imgsz // 4
    parts = {}
    proto_arr = None
    det = None
    for o in outs:
        flat = np.asarray(o).reshape(-1)
        size = flat.size
        if size == 32 * proto * proto:
            parts["proto"] = flat.reshape(32, proto, proto)
            proto_arr = parts["proto"]
        elif size == 116 * anchors:
            parts["det"] = flat.reshape(116, anchors)
        elif size == 4 * anchors:
            parts["boxes"] = flat.reshape(4, anchors)
        elif size == 80 * anchors:
            parts["scores"] = flat.reshape(80, anchors)
        elif size == 32 * anchors:
            parts["coeffs"] = flat.reshape(32, anchors)
    if "det" in parts:
        det = parts["det"].T
    elif all(k in parts for k in ("boxes", "scores", "coeffs")):
        det = np.concatenate([parts["boxes"], parts["scores"], parts["coeffs"]], axis=0).T
    if det is None or proto_arr is None:
        raise RuntimeError(f"unexpected outputs: {[np.asarray(o).size for o in outs]} for imgsz={imgsz} "
                           f"(expected {116 * anchors} and {32 * proto * proto}, or the 4 split outputs)")
    return det, proto_arr, proto


def postprocess(outs, img_shape, lb, imgsz, conf_thres=0.001, iou_thres=0.7, max_det=300):
    h, w = img_shape
    new_w, new_h, pad_l, pad_t = lb
    pred, proto, proto_res = split_outputs(outs, imgsz)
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
    proto_flat = proto.reshape(32, -1)
    dets = []
    for i in range(boxes.shape[0]):
        bx = boxes[i]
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
        logits = (coeffs[i] @ proto_flat).reshape(proto_res, proto_res).astype(np.float32)
        logits = cv2.resize(logits, (imgsz, imgsz), interpolation=cv2.INTER_LINEAR)
        logits = logits[pad_t:pad_t + new_h, pad_l:pad_l + new_w]
        logits = cv2.resize(logits, (w, h), interpolation=cv2.INTER_LINEAR)
        mask = logits > 0.0
        cols = (np.arange(w) >= ox1) & (np.arange(w) < ox2)
        rows = (np.arange(h) >= oy1) & (np.arange(h) < oy2)
        cropped = mask & rows[:, None] & cols[None, :]
        if not cropped.any():
            continue
        bbox = [float(ox1), float(oy1), float(ox2 - ox1), float(oy2 - oy1)]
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
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--end", type=int, default=0)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--conf", type=float, default=0.001)
    ap.add_argument("--iou", type=float, default=0.7)
    ap.add_argument("--max-det", type=int, default=300)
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
    if args.end:
        rows = rows[args.start:args.end]
    elif args.start:
        rows = rows[args.start:]

    results = []
    done = set()
    if args.resume and os.path.isfile(args.out):
        with open(args.out, encoding="utf-8") as fh:
            results = json.load(fh)
        done = {d["image_id"] for d in results}
    todo = [r for r in rows if r[1] not in done]
    rknn = RKNN(args.model)
    for idx, (fname, image_id, w, h) in enumerate(todo):
        img = cv2.imread(os.path.join(args.images, fname))
        if img is None:
            print("missing", fname, file=sys.stderr)
            continue
        canvas, lb = letterbox(img, args.imgsz)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        outs = rknn.run(rgb.reshape(1, args.imgsz, args.imgsz, 3))
        dets = postprocess(outs, img.shape[:2], lb, args.imgsz,
                           conf_thres=args.conf, iou_thres=args.iou, max_det=args.max_det)
        for d in dets:
            d["image_id"] = image_id
        results.extend(dets)
        if (idx + 1) % 10 == 0:
            print(f"  {idx + 1}/{len(todo)} dets={len(results)}", flush=True)
    rknn.close()
    tmp = args.out + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(results, fh)
    os.replace(tmp, args.out)
    print(f"wrote {len(results)} detections (processed {len(todo)}) -> {args.out}")


if __name__ == "__main__":
    main()
