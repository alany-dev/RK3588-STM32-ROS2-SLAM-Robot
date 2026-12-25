#!/usr/bin/env python3
"""Verify single-frame RGA-path native outputs against the standard RKNN API on the
exact same RGA-preprocessed RGB input image."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN


def stats(a, b):
    a = np.asarray(a, dtype=np.float32)
    b = np.asarray(b, dtype=np.float32)
    finite = np.isfinite(a) & np.isfinite(b)
    p = a[finite].astype(np.float64)
    r = b[finite].astype(np.float64)
    d = np.abs(p - r)
    return {
        "exact_fraction": float(np.mean(a == b)),
        "finite_pairs": int(finite.sum()),
        "nonfinite_a": int(np.size(a) - np.count_nonzero(np.isfinite(a))),
        "nonfinite_b": int(np.size(b) - np.count_nonzero(np.isfinite(b))),
        "max_abs_finite": float(np.max(d)) if d.size else 0.0,
        "mean_abs_finite": float(np.mean(d)) if d.size else 0.0,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--single-dir", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rk = RKNN(args.model)
    result = {}
    for name in sorted(os.listdir(args.single_dir)):
        d = os.path.join(args.single_dir, name)
        inp_path = os.path.join(d, "input_rgb.bin")
        if not os.path.isfile(inp_path):
            continue
        rgb = np.fromfile(inp_path, dtype=np.uint8).reshape(640, 640, 3)
        outs = rk.run(np.ascontiguousarray(rgb).reshape(1, 640, 640, 3))
        det_std = proto_std = None
        for o in outs:
            a = np.asarray(o, dtype=np.float32)
            if a.size == 116 * 8400:
                det_std = a.reshape(116, 8400)
            elif a.size == 32 * 160 * 160:
                proto_std = a.reshape(32, 160, 160)
        det = np.fromfile(os.path.join(d, "out0.bin"), dtype=np.uint16).view(np.float16).astype(np.float32).reshape(116, 8400)
        proto_hwc = np.fromfile(os.path.join(d, "out1.bin"), dtype=np.uint16).view(np.float16).astype(np.float32).reshape(160, 160, 32)
        proto = np.ascontiguousarray(proto_hwc.transpose(2, 0, 1))
        result[name] = {"det": stats(det, det_std), "proto": stats(proto, proto_std)}
        print(name, json.dumps(result[name]), flush=True)
    rk.close()
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)


if __name__ == "__main__":
    main()