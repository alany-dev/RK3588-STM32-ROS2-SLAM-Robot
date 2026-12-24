#!/usr/bin/env python3
"""Board-side one2one-head YOLO26 seg eval (no NMS, topK class-anchor pairs) -> COCO JSON.

Contract of seg_matrix_export_one2one.py:
  output0 [1,116,anchors]: xyxy boxes (input px) + sigmoid class scores + 32 mask coeffs
  output1 [1,32,p,p]: prototypes
Postprocess mirrors Ultralytics end2end topK (max_det class-anchor pairs, conf filter, no NMS)
with mask logits = coeff @ proto, bilinear upsample, letterbox unpad, box crop.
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
    nw, nh = round(w * scale), round(h * scale)
    r = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    c = np.full((imgsz, imgsz, 3), 114, np.uint8)
    pl, pt = (imgsz - nw) // 2, (imgsz - nh) // 2
    c[pt:pt + nh, pl:pl + nw] = r
    return c, (nw, nh, pl, pt)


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
    anchors = (imgsz // 8) ** 2 + (imgsz // 16) ** 2 + (imgsz // 32) ** 2
    proto = imgsz // 4
    det = proto_arr = None
    for o in outs:
        flat = np.asarray(o).reshape(-1)
        if flat.size == 116 * anchors:
            det = flat.reshape(116, anchors).T
        elif flat.size == 32 * proto * proto:
            proto_arr = flat.reshape(32, proto, proto)
    if det is None or proto_arr is None:
        raise RuntimeError(f"unexpected outputs: {[np.asarray(o).size for o in outs]} for imgsz={imgsz}")
    return det, proto_arr, proto


def postprocess(outs, img_shape, lb, imgsz, conf_thres=0.001, max_det=300):
    h, w = img_shape
    nw, nh, pl, pt = lb
    pred, proto, proto_res = split_outputs(outs, imgsz)
    boxes = pred[:, :4]
    scores = pred[:, 4:84]
    coeffs = pred[:, 84:116]
    # one2one topK over class-anchor pairs (no NMS)
    flat = scores.reshape(-1)
    order = np.argsort(-flat)
    sel = order[flat[order] > conf_thres][:max_det]
    if sel.size == 0:
        return []
    a_idx = sel // 80
    c_idx = sel % 80
    flat_idx = sel
    proto_flat = proto.reshape(32, -1)
    dets = []
    for k in range(sel.size):
        ai = int(a_idx[k])
        bx = boxes[ai]
        x1, y1, x2, y2 = float(bx[0]), float(bx[1]), float(bx[2]), float(bx[3])
        if not np.isfinite([x1, y1, x2, y2]).all():
            continue
        ox1 = (x1 - pl) * w / nw
        oy1 = (y1 - pt) * h / nh
        ox2 = (x2 - pl) * w / nw
        oy2 = (y2 - pt) * h / nh
        if ox2 <= 0 or oy2 <= 0 or ox1 >= w or oy1 >= h:
            continue
        ox1, oy1 = max(0.0, ox1), max(0.0, oy1)
        ox2, oy2 = min(float(w), ox2), min(float(h), oy2)
        if ox2 - ox1 < 1 or oy2 - oy1 < 1:
            continue
        logits = (coeffs[ai] @ proto_flat).reshape(proto_res, proto_res).astype(np.float32)
        logits = cv2.resize(logits, (imgsz, imgsz), interpolation=cv2.INTER_LINEAR)
        logits = logits[pt:pt + nh, pl:pl + nw]
        logits = cv2.resize(logits, (w, h), interpolation=cv2.INTER_LINEAR)
        mask = logits > 0.0
        cols = (np.arange(w) >= ox1) & (np.arange(w) < ox2)
        rows = (np.arange(h) >= oy1) & (np.arange(h) < oy2)
        cropped = mask & rows[:, None] & cols[None, :]
        if not cropped.any():
            continue
        dets.append({
            "image_id": None,
            "category_id": int(COCO_CAT_IDS[int(c_idx[k])]),
            "segmentation": {"size": [int(h), int(w)], "counts": rle_encode(cropped)},
            "bbox": [float(ox1), float(oy1), float(ox2 - ox1), float(oy2 - oy1)],
            "score": float(flat[flat_idx[k]]),
        })
    return dets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--end", type=int, default=0)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--conf", type=float, default=0.001)
    ap.add_argument("--max-det", type=int, default=300)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = []
    with open(args.list) as fh:
        for line in fh:
            p = line.strip().split()
            if len(p) >= 4:
                rows.append((p[0], int(p[1]), int(p[2]), int(p[3])))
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
            continue
        canvas, lb = letterbox(img, args.imgsz)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        outs = rknn.run(rgb.reshape(1, args.imgsz, args.imgsz, 3))
        dets = postprocess(outs, img.shape[:2], lb, args.imgsz, conf_thres=args.conf, max_det=args.max_det)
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
