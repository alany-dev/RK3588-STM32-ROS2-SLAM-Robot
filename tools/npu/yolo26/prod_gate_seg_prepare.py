#!/usr/bin/env python3
"""Build 1536x864 NV12 fixtures for the seg production-path consistency gate.

Keeps the existing /home/cat/work/npu-bench/nyu_1536x864.nv12 and adds NV12
frames made from COCO val2017 images (stretched to 1536x864, BT.601 limited,
same rgb_to_nv12 as the depth gate).
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from prod_gate_nv12 import rgb_to_nv12

DEFAULT_COCO = [
    "000000000139.jpg",
    "000000001000.jpg",
    "000000001761.jpg",
    "000000012576.jpg",
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--meta", required=True)
    ap.add_argument("--existing", nargs="*", default=[])
    ap.add_argument("--coco-dir", default="/home/cat/work/npu-bench/val2017")
    ap.add_argument("--coco", nargs="*", default=DEFAULT_COCO)
    ap.add_argument("--frame", nargs=2, type=int, default=[864, 1536], metavar=("H", "W"))
    args = ap.parse_args()
    FH, FW = args.frame
    os.makedirs(args.out_dir, exist_ok=True)
    rows = []
    for path in args.existing:
        if not os.path.exists(path):
            print("missing existing NV12", path, file=sys.stderr)
            continue
        size = os.path.getsize(path)
        if size != FH * FW * 3 // 2:
            print("skip existing NV12 with wrong size", path, size, file=sys.stderr)
            continue
        name = os.path.splitext(os.path.basename(path))[0]
        rows.append({"name": name, "nv12": path, "source": "existing",
                     "src_hw": [FH, FW]})
    for fname in args.coco:
        fpath = os.path.join(args.coco_dir, fname)
        img = cv2.imread(fpath)
        if img is None:
            print("missing COCO image", fpath, file=sys.stderr)
            continue
        h, w = img.shape[:2]
        frame = cv2.resize(img, (FW, FH), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        nv12 = rgb_to_nv12(rgb)
        name = "coco_" + os.path.splitext(fname)[0]
        out_path = os.path.join(args.out_dir, name + ".nv12")
        nv12.tofile(out_path)
        rows.append({"name": name, "nv12": out_path, "source": fpath,
                     "src_hw": [int(h), int(w)], "frame_hw": [FH, FW]})
    with open(args.list, "w", encoding="utf-8") as fh:
        for row in rows:
            fh.write(f"{row['name']}\t{row['nv12']}\n")
    with open(args.meta, "w", encoding="utf-8") as fh:
        json.dump({"frame_hw": [FH, FW], "rows": rows}, fh, indent=2)
    print(f"wrote {len(rows)} NV12 fixtures:")
    for row in rows:
        print("  ", row["name"], row["nv12"], row["source"])


if __name__ == "__main__":
    main()