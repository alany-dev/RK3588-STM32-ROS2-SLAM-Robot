#!/usr/bin/env python3
"""Debug production seg differences: input-preprocess hypotheses + layout checks."""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_seg_board import letterbox
from rknn_ctypes import RKNN

DET_SIZE = 116 * 8400
PROTO_SIZE = 32 * 160 * 160


def stats(a, b):
    a = np.asarray(a, np.float32)
    b = np.asarray(b, np.float32)
    d = a - b
    finite = np.isfinite(d)
    denom = float(np.sqrt(np.sum(b.astype(np.float64) ** 2)))
    return {
        "mean_abs": float(np.mean(np.abs(d[finite]))),
        "max_abs": float(np.max(np.abs(d[finite]))),
        "rel_l2": float(np.sqrt(np.sum(d[finite].astype(np.float64) ** 2)) / max(denom, 1e-12)),
        "corr": float(np.corrcoef(a[finite].ravel(), b[finite].ravel())[0, 1]),
        "nonfinite": int(np.size(a) - np.count_nonzero(np.isfinite(a))),
        "a_zero_frac": float(np.mean(a == 0.0)),
        "b_zero_frac": float(np.mean(b == 0.0)),
    }


def prod_f16(path, dims):
    raw = np.fromfile(path, dtype=np.uint16).view(np.float16).astype(np.float32)
    return raw.reshape([int(d) for d in dims])


def run_outs(rk, inp):
    outs = rk.run(np.ascontiguousarray(inp).reshape(1, 640, 640, 3))
    det = proto = None
    for o in outs:
        a = np.asarray(o, np.float32)
        if a.size == DET_SIZE:
            det = a.reshape(116, 8400)
        elif a.size == PROTO_SIZE:
            proto = a.reshape(32, 160, 160)
    return det, proto


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--nv12", required=True)
    ap.add_argument("--prod-det", required=True)
    ap.add_argument("--prod-proto", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    nv = np.fromfile(args.nv12, dtype=np.uint8).reshape(864 * 3 // 2, 1536)
    rgb = cv2.cvtColor(nv, cv2.COLOR_YUV2RGB_NV12)
    canvas, lb = letterbox(rgb, 640)  # lb=(640,360,0,140)
    new_w, new_h, pad_l, pad_t = lb
    resized = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    inputs = {}
    inputs["cv2_rgb_letterbox"] = canvas
    bgr_canvas, _ = letterbox(rgb[:, :, ::-1], 640)
    inputs["bgr_swapped_letterbox"] = bgr_canvas
    top = np.full((640, 640, 3), 114, dtype=np.uint8)
    top[0:new_h, 0:new_w] = resized
    inputs["image_at_top_no_offset"] = top
    inputs["stretch_640"] = cv2.resize(rgb, (640, 640), interpolation=cv2.INTER_LINEAR)
    # letterbox content drawn with the image's red/blue swapped only inside the image area
    sw = np.full((640, 640, 3), 114, dtype=np.uint8)
    sw[pad_t : pad_t + new_h, pad_l : pad_l + new_w] = resized[:, :, ::-1]
    inputs["bgr_image_area_only"] = sw
    prod_det = prod_f16(args.prod_det, [1, 116, 8400]).squeeze()
    prod_proto_hwc = prod_f16(args.prod_proto, [1, 160, 160, 32]).squeeze()
    prod_proto = np.ascontiguousarray(prod_proto_hwc.transpose(2, 0, 1))
    rk = RKNN(args.model)
    result = {
        "nv12": args.nv12,
        "lb": list(lb),
        "prod_det_nonfinite": int(np.size(prod_det) - np.count_nonzero(np.isfinite(prod_det))),
        "prod_det_finite_range": [float(np.nanmin(prod_det)), float(np.nanmax(prod_det))],
        "prod_det_zero_frac": float(np.mean(prod_det == 0.0)),
        "candidates": {},
    }
    nf = np.argwhere(~np.isfinite(prod_det))
    result["nonfinite_locations"] = [[int(r), int(c), float(prod_det[r, c])] for r, c in nf[:30]]
    # layout hypotheses
    raw_det = np.fromfile(args.prod_det, dtype=np.uint16).view(np.float16).astype(np.float32)
    layouts = {
        "as_116x8400": raw_det.reshape(116, 8400),
        "as_8400x116_transposed": raw_det.reshape(8400, 116).T,
    }
    result["layout_vs_ref"] = {}
    ref_det, ref_proto = None, None
    for name, inp in inputs.items():
        det, proto = run_outs(rk, inp)
        if name == "cv2_rgb_letterbox":
            ref_det, ref_proto = det, proto
            result["ref_det_finite"] = int(np.size(det) - np.count_nonzero(np.isfinite(det)))
            result["ref_det_range"] = [float(det.min()), float(det.max())]
            result["ref_det_zero_frac"] = float(np.mean(det == 0.0))
        result["candidates"][name] = {
            "det": stats(prod_det, det),
            "proto_hwc": stats(prod_proto_hwc, proto.transpose(1, 2, 0)),
        }
    for name, arr in layouts.items():
        result["layout_vs_ref"][name] = stats(arr, ref_det)
    result["prod_proto_range"] = [float(prod_proto.min()), float(prod_proto.max())]
    result["ref_proto_range"] = [float(ref_proto.min()), float(ref_proto.max())]
    rk.close()
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()