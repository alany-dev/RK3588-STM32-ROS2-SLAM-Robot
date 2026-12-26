#!/usr/bin/env python3
"""16:9 deployment simulation for YOLO26 depth RKNN on NYU val 654.

NYU val images are 640x480 (4:3). To simulate the robot camera aspect (1536x864
16:9) being stretched into a 4:3 model input, center-crop each image and GT to
16:9 (default 640x360), stretch the crop to the model input size, run RKNN, then
resize the prediction back (bilinear align_corners=True) to the crop and compute
the same DepthMetrics protocol against the cropped GT.

Usage: python3 depth_matrix_eval_16x9.py --model M.rknn --images ... --depths ... \
       --imgsz 480 640 --out out.json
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
    ap.add_argument("--imgsz", nargs=2, type=int, default=[480, 640], metavar=("H", "W"))
    ap.add_argument("--crop", nargs=2, type=int, default=[360, 640], metavar=("CH", "CW"))
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    H, W = args.imgsz
    CH, CW = args.crop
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
        h, w = img.shape[:2]
        y0 = (h - CH) // 2
        x0 = (w - CW) // 2
        img_c = img[y0:y0 + CH, x0:x0 + CW]
        gt_c = (gt_mm[y0:y0 + CH, x0:x0 + CW].astype(np.float32) / 1000.0)
        pred = infer(rknn, img_c, H, W)
        for m in modes:
            r = image_metrics(pred, gt_c, m)
            if r:
                rows[m].append(r)
        if (i + 1) % 50 == 0:
            print(f"  {i + 1}/{len(files)}", flush=True)
    rknn.close()

    def agg(rs):
        keys = ["d1", "d2", "d3", "abs_rel", "sq_rel", "rmse", "rmse_log"]
        return {k: float(np.mean([r[k] for r in rs])) for k in keys}

    hh = hashlib.sha256()
    with open(args.model, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            hh.update(chunk)
    res = {
        "model": args.model,
        "model_sha256": hh.hexdigest(),
        "imgsz": [H, W],
        "crop_hw": [CH, CW],
        "simulation": "NYU 640x480 center-crop 16:9, stretch to model input, inverse bilinear align_corners to crop; GT cropped identically",
        "images": len(rows["raw"]),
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
