#!/usr/bin/env python3
"""Board-side metric depth evaluation for YOLO26-depth RKNN, square or rect input.

Generalises eval_depth_board.py (kept untouched): accepts an explicit H W model input
(stretch, no pad/crop) and resizes the predicted depth map back to the original image
with bilinear align_corners=True (Ultralytics protocol). Metrics follow Ultralytics
DepthMetrics per-image protocol; reports raw / median / log-LS alignment.

Usage:
  python3 depth_matrix_eval_depth.py --model M.rknn --images images/val \
      --depths depth/val --imgsz 448 768 --out out.json
"""
import argparse, glob, hashlib, json, os, sys
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN


def resize_align_corners(img, out_h, out_w):
    h, w = img.shape
    if (h, w) == (out_h, out_w):
        return img.astype(np.float32)
    ys = np.linspace(0, h - 1, out_h)
    xs = np.linspace(0, w - 1, out_w)
    y0 = np.floor(ys).astype(np.int64)
    x0 = np.floor(xs).astype(np.int64)
    y1 = np.minimum(y0 + 1, h - 1)
    x1 = np.minimum(x0 + 1, w - 1)
    fy = (ys - y0)[:, None]
    fx = (xs - x0)[None, :]
    top = img[y0][:, x0] * (1.0 - fx) + img[y0][:, x1] * fx
    bot = img[y1][:, x0] * (1.0 - fx) + img[y1][:, x1] * fx
    return (top * (1.0 - fy) + bot * fy).astype(np.float32)


def infer(rknn, img, H, W):
    h, w = img.shape[:2]
    stretched = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(stretched, cv2.COLOR_BGR2RGB)
    out = rknn.run(rgb.reshape(1, H, W, 3))[0]
    pred = out.reshape(H, W)
    return resize_align_corners(pred, h, w)


def image_metrics(pred, gt, align):
    mask = (gt > 0.001) & (gt < 100.0)
    if int(mask.sum()) < 10:
        return None
    p = pred[mask].astype(np.float64)
    g = gt[mask].astype(np.float64)
    if align == "median":
        finite = np.isfinite(p)
        if finite.any():
            scale = np.median(g[finite]) / max(np.median(np.clip(p[finite], 0.001, None)), 1e-6)
            p = p * scale
    elif align == "logls":
        finite = np.isfinite(p) & (p > 0)
        if finite.any():
            lp = np.log(np.clip(p[finite], 0.001, None))
            lg = np.log(g[finite])
            a = np.stack([lp, np.ones_like(lp)], axis=1)
            coef, *_ = np.linalg.lstsq(a, lg, rcond=None)
            p = p.copy()
            p[finite] = np.exp(a @ coef)
    p = np.clip(np.nan_to_num(p, nan=100.0, posinf=100.0, neginf=0.001), 0.001, 100.0)
    th = np.maximum(p / g, g / p)
    return {
        "d1": float(np.mean(th < 1.25)),
        "d2": float(np.mean(th < 1.25 ** 2)),
        "d3": float(np.mean(th < 1.25 ** 3)),
        "abs_rel": float(np.mean(np.abs(p - g) / g)),
        "sq_rel": float(np.mean((p - g) ** 2 / g)),
        "rmse": float(np.sqrt(np.mean((p - g) ** 2))),
        "rmse_log": float(np.sqrt(np.mean((np.log(p) - np.log(g)) ** 2))),
        "n": int(p.size),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--depths", required=True)
    ap.add_argument("--imgsz", nargs=2, type=int, default=[768, 768], metavar=("H", "W"))
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--flip-tta", action="store_true")
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    H, W = args.imgsz
    rknn = RKNN(args.model)
    files = sorted(glob.glob(os.path.join(args.images, "*")))
    if args.limit:
        files = files[:args.limit]
    modes = ["raw", "median", "logls"]
    rows = {m: [] for m in modes}
    for i, f in enumerate(files):
        name = os.path.splitext(os.path.basename(f))[0]
        img = cv2.imread(f)
        if img is None:
            continue
        gt_mm = cv2.imread(os.path.join(args.depths, name + ".png"), cv2.IMREAD_UNCHANGED)
        if gt_mm is None:
            continue
        gt = gt_mm.astype(np.float32) / 1000.0
        pred = infer(rknn, img, H, W)
        if args.flip_tta:
            pred_flip = infer(rknn, cv2.flip(img, 1), H, W)[:, ::-1]
            pred = (pred + pred_flip) / 2.0
        for m in modes:
            r = image_metrics(pred, gt, m)
            if r:
                rows[m].append(r)
        if (i + 1) % 50 == 0:
            print(f"  {i + 1}/{len(files)}", flush=True)
    rknn.close()

    def agg(rs):
        keys = ["d1", "d2", "d3", "abs_rel", "sq_rel", "rmse", "rmse_log"]
        return {k: float(np.mean([r[k] for r in rs])) for k in keys}

    h = hashlib.sha256()
    with open(args.model, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    res = {
        "model": args.model,
        "model_sha256": h.hexdigest(),
        "imgsz": [H, W],
        "preprocess": "stretch(cv2 INTER_LINEAR), RGB; no pad/crop",
        "inverse": "bilinear align_corners=True to original HxW",
        "images": len(rows["raw"]),
        "flip_tta": bool(args.flip_tta),
        "raw": agg(rows["raw"]),
        "median": agg(rows["median"]),
        "logls": agg(rows["logls"]),
    }
    print(json.dumps(res, indent=2))
    if args.out:
        with open(args.out, "w", encoding="utf-8") as fh:
            json.dump(res, fh, indent=2)


if __name__ == "__main__":
    main()
