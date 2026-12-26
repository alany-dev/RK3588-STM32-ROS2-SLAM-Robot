#!/usr/bin/env python3
"""Build a fixed, letterboxed calibration set for seg INT8 PTQ (seg-matrix, ticket 19).

The RKNN Toolkit calibration loader expects image paths and resizes them to the model
input.  We pre-letterbox the source images to the exact eval preprocessing (gray 114,
RGB order preserved by saving through OpenCV as JPEG) so calibration sees the same
border/content distribution as the board evaluation.

The manifest records every source path, the deterministic sampling seed and SHA256s of
the calibration files and the dataset list.
"""
import argparse
import hashlib
import json
import random
import time
from pathlib import Path

import cv2
import numpy as np


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def letterbox(img, imgsz):
    h, w = img.shape[:2]
    scale = min(imgsz / w, imgsz / h)
    new_w, new_h = round(w * scale), round(h * scale)
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    pad_l, pad_t = (imgsz - new_w) // 2, (imgsz - new_h) // 2
    canvas = np.full((imgsz, imgsz, 3), 114, dtype=np.uint8)
    canvas[pad_t:pad_t + new_h, pad_l:pad_l + new_w] = resized
    return canvas


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src-dir", required=True)
    ap.add_argument("--glob", default="*.jpg")
    ap.add_argument("--count", type=int, default=128)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--mode", choices=["random", "first"], default="random")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--jpeg-quality", type=int, default=95)
    args = ap.parse_args()

    src_dir = Path(args.src_dir).expanduser().resolve()
    files = sorted(p for p in src_dir.glob(args.glob) if p.is_file())
    if not files:
        raise SystemExit(f"no files matching {args.glob} in {src_dir}")
    if args.mode == "random":
        if len(files) > args.count:
            files = sorted(random.Random(args.seed).sample(files, args.count))
    else:
        files = files[:args.count]
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    list_path = out_dir / "calib_list.txt"
    records = []
    lines = []
    t0 = time.time()
    for idx, src in enumerate(files):
        img = cv2.imread(str(src), cv2.IMREAD_COLOR)
        if img is None:
            raise SystemExit(f"cv2 could not read {src}")
        canvas = letterbox(img, args.imgsz)
        dst = out_dir / f"{idx:04d}_{src.stem}.jpg"
        cv2.imwrite(str(dst), canvas, [int(cv2.IMWRITE_JPEG_QUALITY), args.jpeg_quality])
        lines.append(str(dst))
        records.append({
            "source": str(src),
            "source_sha256": sha256_file(src),
            "calib": dst.name,
            "calib_sha256": sha256_file(dst),
            "src_size": [img.shape[1], img.shape[0]],
            "pad": [int((args.imgsz - round(img.shape[1] * min(args.imgsz / img.shape[1], args.imgsz / img.shape[0]))) // 2),
                    int((args.imgsz - round(img.shape[0] * min(args.imgsz / img.shape[1], args.imgsz / img.shape[0]))) // 2)],
        })
    list_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    manifest = {
        "name": out_dir.name,
        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "src_dir": str(src_dir),
        "glob": args.glob,
        "available_sources": len(list(src_dir.glob(args.glob))),
        "count": len(lines),
        "sampling": {"mode": args.mode, "seed": args.seed},
        "imgsz": args.imgsz,
        "preprocess": {"mode": "letterbox", "pad_value": 114, "interpolation": "bilinear",
                       "saved_format": "jpeg", "jpeg_quality": args.jpeg_quality,
                       "color": "BGR read / BGR saved; RKNN Toolkit applies its own model channel order"},
        "calib_list": str(list_path),
        "calib_list_sha256": sha256_file(list_path),
        "seconds": round(time.time() - t0, 1),
        "files": records,
    }
    (out_dir / "calib_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: manifest[k] for k in ("name", "count", "imgsz", "calib_list", "calib_list_sha256", "seconds")}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
