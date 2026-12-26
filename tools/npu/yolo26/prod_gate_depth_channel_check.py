#!/usr/bin/env python3
"""Channel-order control for the production depth path.

Compares the production RknnModelExecutor output against the standard-API
reference run with (a) the correct RGB input and (b) a channel-swapped BGR
input.  If production matched BGR much better, RGA's RGB_888 write would be
swapped.  Only a few frames are needed; run under the NPU flock.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN


def load_prod_meta(paths):
    rows = {}
    for path in paths:
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    row = json.loads(line)
                    rows[row["name"]] = row
    return rows


def prod_to_hw(meta, bin_path):
    q = np.fromfile(bin_path, dtype=np.int8)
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
    return (arr.astype(np.float32) - float(meta["zp"])) * float(meta["scale"])


def diff(a, b):
    d = a - b
    denom = float(np.sqrt(np.sum(b.astype(np.float64) ** 2)))
    return {"mean_abs": float(np.mean(np.abs(d))), "max_abs": float(np.max(np.abs(d))),
            "rel_l2": float(np.sqrt(np.sum(d.astype(np.float64) ** 2)) / max(denom, 1e-12)),
            "corr": float(np.corrcoef(a.ravel(), b.ravel())[0, 1])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--prod-meta", nargs="+", required=True)
    ap.add_argument("--frames", type=int, default=3)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    prod_meta = load_prod_meta(args.prod_meta)
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(tuple(line.split("\t", 1)))
    rows = rows[: args.frames]
    rknn = RKNN(args.model)
    result = []
    for name, nv_path in rows:
        nv = np.fromfile(nv_path, dtype=np.uint8).reshape(864 * 3 // 2, 1536)
        rgb = cv2.cvtColor(nv, cv2.COLOR_YUV2RGB_NV12)
        inp_rgb = cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_LINEAR)
        inp_bgr = cv2.resize(rgb[:, :, ::-1], (640, 480), interpolation=cv2.INTER_LINEAR)
        ref_rgb = rknn.run(np.ascontiguousarray(inp_rgb).reshape(1, 480, 640, 3))[0].reshape(480, 640)
        ref_bgr = rknn.run(np.ascontiguousarray(inp_bgr).reshape(1, 480, 640, 3))[0].reshape(480, 640)
        prod = prod_to_hw(prod_meta[name], os.path.join(args.prod_dir, name + ".bin"))
        row = {"name": name,
               "prod_vs_ref_rgb": diff(prod, ref_rgb),
               "prod_vs_ref_bgr_swapped": diff(prod, ref_bgr),
               "ref_rgb_vs_ref_bgr_swapped": diff(ref_rgb, ref_bgr)}
        result.append(row)
        print(name, json.dumps(row), flush=True)
    rknn.close()
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump({"frames": result}, fh, indent=2)


if __name__ == "__main__":
    main()