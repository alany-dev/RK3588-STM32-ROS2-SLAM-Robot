#!/usr/bin/env python3
"""Reference path for depth on the exact same NV12 frames as production.

Input: the 1536x864 NV12 files built by prod_gate_depth_prepare.py.
Reference pipeline: cv2.cvtColor(NV12 -> RGB, BT.601 limited) -> cv2.resize
1536x864 -> 640x480 (INTER_LINEAR) -> standard RKNN API (rknn_ctypes,
want_float) -> dequantized float output.  Also measures the raw-output
difference against the production RknnModelExecutor output for the same
frame (same model, same NV12): this isolates RGA vs cv2 preprocessing /
zero-copy IO from the NV12 round trip.
"""
import argparse
import hashlib
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN
from depth_matrix_eval_16x9 import image_metrics, resize_align_corners

MODES = ["raw", "median", "logls"]
KEYS = ["d1", "d2", "d3", "abs_rel", "sq_rel", "rmse", "rmse_log"]


def read_list(path, start, end):
    rows = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            name, path_part = line.split("\t", 1)
            rows.append((name, path_part))
    if end < 0 or end > len(rows):
        end = len(rows)
    return rows[max(0, start) : end]


def read_jsonl(path):
    rows = {}
    if not path or not os.path.exists(path):
        return rows
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                row = json.loads(line)
                rows[row["name"]] = row
    return rows


def raw_to_hw(meta, raw):
    dtype = {"int8": np.int8, "uint8": np.uint8}[meta["dtype"]]
    q = np.frombuffer(raw, dtype=dtype)
    dims = [int(d) for d in meta["dims"]]
    n = 1
    for d in dims:
        n *= d
    if q.size == n:
        arr = q.reshape(dims).squeeze()
    else:
        h, w = dims[1], dims[2]
        ws = int(meta.get("w_stride") or w)
        arr = q[: h * ws].reshape(h, ws)[:, :w]
    return arr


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
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--prepare-meta", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--prod-meta", nargs="*", default=[])
    ap.add_argument("--prod-per-image", default="")
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--end", type=int, default=-1)
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-image", required=True)
    ap.add_argument("--samples-dir", default="")
    ap.add_argument("--sample-count", type=int, default=5)
    args = ap.parse_args()
    with open(args.prepare_meta, encoding="utf-8") as fh:
        prep = json.load(fh)
    by_name = {r["name"]: r for r in prep["rows"]}
    prod_meta = {}
    for path in args.prod_meta:
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    row = json.loads(line)
                    prod_meta[row["name"]] = row
    rows = read_list(args.list, args.start, args.end)
    rknn = RKNN(args.model)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    out_rows = []
    diffs = []
    run_ms = []
    sample_names = set(name for name, _ in rows[: args.sample_count])
    if args.samples_dir:
        os.makedirs(args.samples_dir, exist_ok=True)
    frame_bytes = 1536 * 864 * 3 // 2
    for idx, (name, nv_path) in enumerate(rows):
        nv = np.fromfile(nv_path, dtype=np.uint8)
        if nv.size != frame_bytes:
            print("bad NV12", name, nv.size, file=sys.stderr)
            continue
        rgb = cv2.cvtColor(nv.reshape(864 * 3 // 2, 1536), cv2.COLOR_YUV2RGB_NV12)
        inp = cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_LINEAR)
        t0 = time.perf_counter()
        out = rknn.run(np.ascontiguousarray(inp).reshape(1, 480, 640, 3))[0]
        run_ms.append((time.perf_counter() - t0) * 1000.0)
        pred = np.asarray(out, dtype=np.float32).reshape(480, 640)
        rec = by_name[name]
        y0, x0 = [int(v) for v in rec["crop_y0x0"]]
        ch, cw = [int(v) for v in rec["crop_hw"]]
        gt_mm = cv2.imread(rec["gt"], cv2.IMREAD_UNCHANGED)
        gt_c = gt_mm[y0 : y0 + ch, x0 : x0 + cw].astype(np.float32) / 1000.0
        pred_c = resize_align_corners(pred, ch, cw)
        row = {"name": name}
        for mode in MODES:
            row[mode] = image_metrics(pred_c, gt_c, mode)
        meta = prod_meta.get(name)
        bin_path = os.path.join(args.prod_dir, name + ".bin")
        if meta is not None and os.path.exists(bin_path):
            with open(bin_path, "rb") as fh:
                raw = fh.read()
            q = raw_to_hw(meta, raw)
            prod = (q.astype(np.float32) - float(meta["zp"])) * float(meta["scale"])
            d = pred - prod
            denom = float(np.sqrt(np.sum(prod.astype(np.float64) ** 2)))
            corr = float(np.corrcoef(pred.ravel(), prod.ravel())[0, 1])
            stat = {
                "name": name,
                "max_abs": float(np.max(np.abs(d))),
                "mean_abs": float(np.mean(np.abs(d))),
                "rmse": float(np.sqrt(np.mean(d * d))),
                "rel_l2": float(np.sqrt(np.sum(d.astype(np.float64) ** 2)) / max(denom, 1e-12)),
                "corr": corr,
            }
            row["prod_diff"] = stat
            diffs.append(stat)
        out_rows.append(row)
        with open(args.per_image, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(row) + "\n")
        if args.samples_dir and name in sample_names:
            np.save(os.path.join(args.samples_dir, name + "_ref_c.npy"), pred_c)
            if meta is not None and os.path.exists(bin_path):
                arr = prod_c = resize_align_corners(prod, ch, cw)
                np.save(os.path.join(args.samples_dir, name + "_prod_c.npy"), arr)
        if (idx + 1) % 50 == 0:
            print(f"  {idx + 1}/{len(rows)}", flush=True)
    rknn.close()
    result = {
        "protocol": "same NV12 -> cv2 BT.601 NV12->RGB -> cv2 INTER_LINEAR resize 1536x864->640x480 -> standard RKNN API want_float",
        "model": args.model,
        "model_sha256": sha256_file(args.model),
        "images": len(out_rows),
        "modes": {mode: aggregate(out_rows, mode) for mode in MODES},
        "run_ms_mean": float(np.mean(run_ms)) if run_ms else 0.0,
        "run_ms_p50": float(np.percentile(run_ms, 50)) if run_ms else 0.0,
        "run_ms_p95": float(np.percentile(run_ms, 95)) if run_ms else 0.0,
    }
    if diffs:
        result["prod_vs_ref_output"] = {
            "frames": len(diffs),
            "max_abs_max": max(d["max_abs"] for d in diffs),
            "mean_abs_mean": float(np.mean([d["mean_abs"] for d in diffs])),
            "rmse_mean": float(np.mean([d["rmse"] for d in diffs])),
            "rel_l2_mean": float(np.mean([d["rel_l2"] for d in diffs])),
            "corr_min": min(d["corr"] for d in diffs),
            "corr_mean": float(np.mean([d["corr"] for d in diffs])),
        }
    prod_rows = read_jsonl(args.prod_per_image)
    if prod_rows:
        paired = {mode: {k: [] for k in KEYS} for mode in MODES}
        count = 0
        for row in out_rows:
            prow = prod_rows.get(row["name"])
            if prow is None:
                continue
            count += 1
            for mode in MODES:
                if not row.get(mode) or not prow.get(mode):
                    continue
                for k in KEYS:
                    paired[mode][k].append(prow[mode][k] - row[mode][k])
        result["production_minus_ref_metrics"] = {
            "images": count,
            "modes": {
                mode: {
                    k: {
                        "mean_delta": float(np.mean(vals)) if vals else None,
                        "max_abs_delta": float(np.max(np.abs(vals))) if vals else None,
                    }
                    for k, vals in paired[mode].items()
                }
                for mode in MODES
            },
        }
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    print(json.dumps({k: result[k] for k in result if k not in ("protocol",)}, indent=2))


if __name__ == "__main__":
    main()