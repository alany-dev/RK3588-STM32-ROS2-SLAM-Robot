#!/usr/bin/env python3
"""Evaluate depth outputs from the production RknnModelExecutor path.

Reads the raw INT8 tensor bytes written by prod_gate_depth plus its JSONL
metadata, dequantizes with the attr scale/zp reported by the executor, applies
the same 16:9 inverse-resize and DepthMetrics protocol as
depth_matrix_eval_16x9.py, and writes per-image + aggregate JSON.
"""
import argparse
import hashlib
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_matrix_eval_16x9 import image_metrics, resize_align_corners

MODES = ["raw", "median", "logls"]
KEYS = ["d1", "d2", "d3", "abs_rel", "sq_rel", "rmse", "rmse_log"]
PROTOCOL = ("NYU 640x480 center-crop 640x360 -> cv2 upsample 1536x864 RGB -> "
            "BT.601 limited NV12 -> production RGA stretch to 640x480 -> INT8 "
            "native output dequant (q-zp)*scale -> bilinear align_corners "
            "inverse to 640x360; GT cropped identically")


def read_jsonl(paths):
    rows = []
    for path in paths:
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    rows.append(json.loads(line))
    return rows


def raw_to_hw(meta, raw):
    """Decode RawTensor bytes into the logical (480,640) output grid."""
    dtype = {"int8": np.int8, "uint8": np.uint8}.get(meta["dtype"])
    if dtype is None:
        raise ValueError("unexpected depth dtype %r" % (meta["dtype"],))
    q = np.frombuffer(raw, dtype=dtype)
    dims = [int(d) for d in meta["dims"]]
    n = 1
    for d in dims:
        n *= d
    if q.size == n:
        arr = q.reshape(dims).squeeze()
    else:
        # Native output may carry row padding; dims are the logical [1,H,W,1].
        if len(dims) != 4 or dims[0] != 1 or dims[3] != 1:
            raise ValueError("cannot handle padded depth tensor dims %r (bytes %d)" % (dims, q.size))
        h, w = dims[1], dims[2]
        ws = int(meta.get("w_stride") or w)
        if ws < w or q.size < h * ws:
            raise ValueError("cannot reconstruct padded tensor dims=%r w_stride=%d bytes=%d" % (dims, ws, q.size))
        arr = q[: h * ws].reshape(h, ws)[:, :w]
    if arr.shape == (640, 480):
        arr = arr.T
    if arr.shape != (480, 640):
        raise ValueError("unexpected depth output shape %r" % (arr.shape,))
    return arr


def percentile(values, p):
    if not values:
        return 0.0
    ordered = sorted(values)
    pos = p * (len(ordered) - 1)
    lo = int(np.floor(pos))
    hi = int(np.ceil(pos))
    frac = pos - lo
    return float(ordered[lo] * (1.0 - frac) + ordered[hi] * frac)


def aggregate(rows, mode):
    items = [r[mode] for r in rows if r.get(mode)]
    if not items:
        return None
    return {k: float(np.mean([it[k] for it in items])) for k in KEYS}


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prepare-meta", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--prod-meta", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-image", required=True)
    ap.add_argument("--model", default="")
    ap.add_argument("--ref-json", default="")
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()
    with open(args.prepare_meta, encoding="utf-8") as fh:
        prep = json.load(fh)
    by_name = {r["name"]: r for r in prep["rows"]}
    metas = read_jsonl(args.prod_meta)
    if args.limit:
        metas = metas[: args.limit]
    rows = []
    timing = {"prepare_ms": [], "run_ms": []}
    stats = {"raw_zero_frac_max": 0.0, "raw_min": 127, "raw_max": -128,
             "deq_min": float("inf"), "deq_max": float("-inf"), "nonfinite": 0}
    for i, meta in enumerate(metas):
        name = meta["name"]
        rec = by_name.get(name)
        if rec is None:
            print("missing prepare meta for", name, file=sys.stderr)
            continue
        img = cv2.imread(rec["image"])
        gt_mm = cv2.imread(rec["gt"], cv2.IMREAD_UNCHANGED)
        if img is None or gt_mm is None:
            print("missing image/gt for", name, file=sys.stderr)
            continue
        y0, x0 = [int(v) for v in rec["crop_y0x0"]]
        ch, cw = [int(v) for v in rec["crop_hw"]]
        gt_c = gt_mm[y0 : y0 + ch, x0 : x0 + cw].astype(np.float32) / 1000.0
        bin_path = os.path.join(args.prod_dir, name + ".bin")
        with open(bin_path, "rb") as fh:
            raw = fh.read()
        q = raw_to_hw(meta, raw)
        if meta["dtype"] == "int8":
            stats["raw_min"] = min(stats["raw_min"], int(q.min()))
            stats["raw_max"] = max(stats["raw_max"], int(q.max()))
            zero_frac = float(np.mean(q == 0))
            stats["raw_zero_frac_max"] = max(stats["raw_zero_frac_max"], zero_frac)
        pred = (q.astype(np.float32) - float(meta["zp"])) * float(meta["scale"])
        stats["deq_min"] = min(stats["deq_min"], float(pred.min()))
        stats["deq_max"] = max(stats["deq_max"], float(pred.max()))
        stats["nonfinite"] += int(np.size(pred) - np.count_nonzero(np.isfinite(pred)))
        pred_c = resize_align_corners(pred, ch, cw)
        row = {"name": name, "q_min": int(q.min()), "q_max": int(q.max()),
               "q_zero_frac": float(np.mean(q == 0)),
               "pred_min": float(pred.min()), "pred_max": float(pred.max())}
        for mode in MODES:
            row[mode] = image_metrics(pred_c, gt_c, mode)
        rows.append(row)
        timing["prepare_ms"].append(float(meta.get("prepare_ms", 0.0)))
        timing["run_ms"].append(float(meta.get("run_ms", 0.0)))
        with open(args.per_image, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(row) + "\n")
        if (i + 1) % 50 == 0:
            print(f"  {i + 1}/{len(metas)}", flush=True)
    result = {
        "protocol": PROTOCOL,
        "model": args.model,
        "model_sha256": sha256_file(args.model) if args.model else "",
        "input_meta": args.prod_meta,
        "images": len(rows),
        "modes": {},
        "timing_ms": {
            "prepare_p50": percentile(timing["prepare_ms"], 0.50),
            "prepare_p95": percentile(timing["prepare_ms"], 0.95),
            "run_p50": percentile(timing["run_ms"], 0.50),
            "run_p95": percentile(timing["run_ms"], 0.95),
            "run_max": max(timing["run_ms"]) if timing["run_ms"] else 0.0,
        },
        "raw_output_stats": stats,
    }
    for mode in MODES:
        result["modes"][mode] = aggregate(rows, mode)
    med = result["modes"]["median"] or {}
    result["gate"] = {
        "metric_mode": "median",
        "d1_min": 0.78,
        "abs_rel_max": 0.16,
        "d1": med.get("d1"),
        "abs_rel": med.get("abs_rel"),
        "d1_pass": bool(med.get("d1", 0.0) >= 0.78),
        "abs_rel_pass": bool(med.get("abs_rel", 1.0) <= 0.16),
    }
    result["gate"]["pass"] = result["gate"]["d1_pass"] and result["gate"]["abs_rel_pass"]
    if args.ref_json:
        with open(args.ref_json, encoding="utf-8") as fh:
            ref = json.load(fh)
        comparison = {}
        for mode in MODES:
            if mode not in ref or ref[mode] is None or result["modes"][mode] is None:
                continue
            comparison[mode] = {}
            for k in KEYS:
                comparison[mode][k] = {
                    "production": result["modes"][mode][k],
                    "reference": ref[mode][k],
                    "delta": result["modes"][mode][k] - ref[mode][k],
                }
        result["reference_json"] = args.ref_json
        result["reference_comparison"] = comparison
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    print(json.dumps({k: result[k] for k in ["images", "modes", "timing_ms", "gate"]}, indent=2))


if __name__ == "__main__":
    main()