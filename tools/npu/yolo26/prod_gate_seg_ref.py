#!/usr/bin/env python3
"""Reference seg inference on the exact NV12 fixtures (standard RKNN API).

NV12 -> cv2 BT.601 RGB -> cv2 letterbox 640 (grey 114) -> rknn_ctypes
standard API (want_float) -> save detections [116,8400] and prototypes
[32,160,160] (NCHW) as .npy for the CPU compare step.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_seg_board import letterbox
from rknn_ctypes import RKNN

DET_SIZE = 116 * 8400
PROTO_SIZE = 32 * 160 * 160


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--meta", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--src-w", type=int, default=1536)
    ap.add_argument("--src-h", type=int, default=864)
    args = ap.parse_args()
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(tuple(line.split("\t", 1)))
    os.makedirs(args.out_dir, exist_ok=True)
    rknn = RKNN(args.model)
    metas = []
    for name, nv_path in rows:
        nv = np.fromfile(nv_path, dtype=np.uint8)
        if nv.size != args.src_w * args.src_h * 3 // 2:
            raise SystemExit(f"bad NV12 size for {name}: {nv.size}")
        rgb = cv2.cvtColor(
            nv.reshape(args.src_h * 3 // 2, args.src_w), cv2.COLOR_YUV2RGB_NV12)
        canvas, lb = letterbox(rgb, args.imgsz)
        t0 = time.perf_counter()
        outs = rknn.run(np.ascontiguousarray(canvas).reshape(1, args.imgsz, args.imgsz, 3))
        run_ms = (time.perf_counter() - t0) * 1000.0
        det = None
        proto = None
        order = []
        for out in outs:
            arr = np.asarray(out, dtype=np.float32)
            if arr.size == DET_SIZE:
                det = arr.reshape(116, 8400)
                order.append("det")
            elif arr.size == PROTO_SIZE:
                proto = arr.reshape(32, 160, 160)
                order.append("proto")
            else:
                order.append(f"unknown:{arr.size}")
        if det is None or proto is None:
            raise SystemExit(f"unexpected reference outputs for {name}: {order}")
        np.save(os.path.join(args.out_dir, name + "_det.npy"), det)
        np.save(os.path.join(args.out_dir, name + "_proto.npy"), proto)
        metas.append({"name": name, "nv12": nv_path, "output_order": order,
                      "lb": list(lb), "run_ms": run_ms})
        print(f"  {name}: order={order} lb={lb} run={run_ms:.2f}ms")
    rknn.close()
    with open(args.meta, "w", encoding="utf-8") as fh:
        json.dump({"model": args.model, "rows": metas}, fh, indent=2)
    print("wrote", len(metas), "reference outputs ->", args.out_dir)


if __name__ == "__main__":
    main()