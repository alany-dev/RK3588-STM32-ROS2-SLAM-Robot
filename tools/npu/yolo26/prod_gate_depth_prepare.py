#!/usr/bin/env python3
"""Build 16:9 1536x864 NV12 frames for the depth production-path gate (CPU).

Protocol (matches depth_matrix_eval_16x9.py):
  NYU val 640x480 image -> center crop 640x360 (16:9) -> cv2 INTER_LINEAR
  upsample to 1536x864 RGB (simulated EIS output) -> BT.601 limited NV12.
The board tool then runs the production RknnModelExecutor (RGA stretch
1536x864 -> 640x480, zero-copy RKNN input) on each NV12 file.
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from prod_gate_nv12 import rgb_to_nv12


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="/home/cat/work/npu-bench/images/val")
    ap.add_argument("--depths", default="/home/cat/work/npu-bench/val654/depth/val")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--meta", required=True)
    ap.add_argument("--crop", nargs=2, type=int, default=[360, 640], metavar=("CH", "CW"))
    ap.add_argument("--frame", nargs=2, type=int, default=[864, 1536], metavar=("H", "W"))
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()
    CH, CW = args.crop
    FH, FW = args.frame
    os.makedirs(args.out_dir, exist_ok=True)
    files = sorted(glob.glob(os.path.join(args.images, "*")))
    if args.limit:
        files = files[: args.limit]
    rows = []
    list_lines = []
    skipped = 0
    for i, f in enumerate(files):
        name = os.path.splitext(os.path.basename(f))[0]
        img = cv2.imread(f)
        gt_path = os.path.join(args.depths, name + ".png")
        if img is None or not os.path.exists(gt_path):
            skipped += 1
            continue
        h, w = img.shape[:2]
        y0 = (h - CH) // 2
        x0 = (w - CW) // 2
        crop = img[y0 : y0 + CH, x0 : x0 + CW]
        frame = cv2.resize(crop, (FW, FH), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        nv12 = rgb_to_nv12(rgb)
        out_path = os.path.join(args.out_dir, name + ".nv12")
        nv12.tofile(out_path)
        list_lines.append(f"{name}\t{out_path}\n")
        rows.append({
            "name": name,
            "image": f,
            "gt": gt_path,
            "src_hw": [int(h), int(w)],
            "crop_y0x0": [int(y0), int(x0)],
            "crop_hw": [CH, CW],
            "frame_hw": [FH, FW],
            "nv12": out_path,
            "nv12_bytes": int(nv12.size),
        })
        if (i + 1) % 50 == 0:
            print(f"  {i + 1}/{len(files)}", flush=True)
    with open(args.list, "w", encoding="utf-8") as fh:
        fh.writelines(list_lines)
    meta = {
        "protocol": "NYU 640x480 center-crop 640x360 -> cv2 INTER_LINEAR upsample 1536x864 RGB -> BT.601 limited NV12",
        "images_dir": args.images,
        "depths_dir": args.depths,
        "crop_hw": [CH, CW],
        "frame_hw": [FH, FW],
        "images": len(rows),
        "skipped": skipped,
        "rows": rows,
    }
    with open(args.meta, "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=2)
    print(f"wrote {len(rows)} NV12 frames -> {args.out_dir} (skipped {skipped})")


if __name__ == "__main__":
    main()