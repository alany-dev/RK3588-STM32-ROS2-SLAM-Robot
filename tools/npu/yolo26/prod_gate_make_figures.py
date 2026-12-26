#!/usr/bin/env python3
"""Render small evidence figures from the board-side gate outputs."""
import json
import os
import sys

import cv2
import numpy as np


def color_depth(arr, vmax=10.0):
    v = np.clip(arr / vmax, 0.0, 1.0)
    u = (v * 255).astype(np.uint8)
    return cv2.applyColorMap(u, cv2.COLORMAP_TURBO)


def label(img, text):
    out = img.copy()
    cv2.rectangle(out, (0, 0), (out.shape[1], 28), (0, 0, 0), -1)
    cv2.putText(out, text, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def main():
    base = sys.argv[1] if len(sys.argv) > 1 else "/home/cat/work/npu-bench/t19-av/prod_gate"
    # ---------- depth figure ----------
    dbase = os.path.join(base, "depth")
    prep = json.load(open(os.path.join(dbase, "depth_prepare.json")))
    name = "nyu_0000"
    rec = next(r for r in prep["rows"] if r["name"] == name)
    gt = cv2.imread(rec["gt"], cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
    y0, x0 = rec["crop_y0x0"]
    ch, cw = rec["crop_hw"]
    gt_c = gt[y0 : y0 + ch, x0 : x0 + cw]
    prod = np.load(os.path.join(dbase, "samples", name + "_prod_c.npy"))
    ref = np.load(os.path.join(dbase, "samples", name + "_ref_c.npy"))
    diff = np.abs(prod - ref)
    panels = [
        label(color_depth(gt_c), f"GT depth (m)"),
        label(color_depth(prod), "production RGA path"),
        label(color_depth(ref), "cv2 same-NV12 reference"),
        label(color_depth(diff, 2.0), "|production - reference| (0-2m)"),
    ]
    fig = np.concatenate(panels, axis=1)
    cv2.imwrite(os.path.join(dbase, "samples", "depth_sample_nyu_0000.png"), fig)

    # ---------- seg figure ----------
    sbase = os.path.join(base, "seg")
    name = "coco_000000000139"
    nv_path = None
    for line in open(os.path.join(sbase, "seg_list.txt")):
        parts = line.strip().split("\t")
        if parts and parts[0] == name:
            nv_path = parts[1]
    nv = np.fromfile(nv_path, dtype=np.uint8).reshape(864 * 3 // 2, 1536)
    rgb = cv2.cvtColor(nv, cv2.COLOR_YUV2RGB_NV12)
    ref_canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
    ref_canvas[140:500, 0:640] = cv2.resize(rgb, (640, 360), interpolation=cv2.INTER_LINEAR)
    rga_input = np.fromfile(os.path.join(sbase, "single_rga", name, "input_rgb.bin"),
                            dtype=np.uint8).reshape(640, 640, 3)
    diff_in = np.abs(rga_input.astype(np.int32) - ref_canvas.astype(np.int32)).astype(np.uint8)
    diff_in = np.clip(diff_in.astype(np.int32) * 4, 0, 255).astype(np.uint8)
    samples = json.load(open(os.path.join(sbase, "samples_single.json")))
    fx = next(f for f in samples if f["name"] == name)
    def draw(frame, dets, color):
        out = frame.copy()
        for d in dets[:10]:
            x, y, w, h = d["bbox"]
            x1, y1, x2, y2 = int(x), int(y), int(x + w), int(y + h)
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
            cv2.putText(out, f"{d['category_id']}:{d['score']:.2f}", (x1, max(12, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        return out
    ref_frame = draw(rgb, fx["top_ref"], (0, 255, 0))
    prod_frame = draw(rgb, fx["top_prod"], (0, 255, 255))
    # resize the 640x640 input panels to 864 height for side-by-side
    def fit(img):
        h, w = img.shape[:2]
        return cv2.resize(img, (int(round(w * 864.0 / h)), 864), interpolation=cv2.INTER_NEAREST)
    panels = [
        label(ref_frame, "cv2 same-NV12 reference top boxes"),
        label(prod_frame, "production RGA path top boxes"),
        label(fit(ref_canvas), "cv2 letterbox input 640x640"),
        label(fit(rga_input), "RGA letterbox input 640x640"),
        label(fit(diff_in), "|RGA - cv2| input x4"),
    ]
    fig = np.concatenate(panels, axis=1)
    cv2.imwrite(os.path.join(sbase, "samples_single_seg_0139.png"), fig)
    print("wrote figures")


if __name__ == "__main__":
    main()