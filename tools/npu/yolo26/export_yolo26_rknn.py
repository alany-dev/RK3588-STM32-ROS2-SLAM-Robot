#!/usr/bin/env python3
"""Export official YOLO26n-seg (640) and YOLO26n-depth (768) FP16 RKNN models for RK3588.

Tested environment (x86_64):
  python 3.10, rknn-toolkit2 2.3.2, ultralytics 8.4.250, torch 2.4.0+cpu,
  onnx 1.16.1, onnxruntime 1.19.2, numpy 1.26.4, opencv-python 4.11.0.86

Usage:
  python3 export_yolo26_rknn.py --weights-dir ~/rknn232/weights --out-dir models
"""
import argparse
import json
import shutil
import time
from importlib import metadata
from pathlib import Path

from packaging.version import Version

JOBS = [
    ("yolo26n-seg.pt", 640, "yolo26n-seg-rk3588.rknn", "segment"),
    ("yolo26n-depth.pt", 768, "yolo26n-depth-rk3588.rknn", "depth"),
]


def pkg_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--only", choices=["seg", "depth"], default=None)
    args = ap.parse_args()

    toolkit = pkg_version("rknn-toolkit2")
    if toolkit is None or not (Version("2.3.2") <= Version(toolkit) < Version("2.5")):
        raise SystemExit(f"rknn-toolkit2 2.3.2..<2.5 required, found {toolkit}")
    from ultralytics import YOLO

    weights_dir = Path(args.weights_dir).expanduser().resolve()
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    env = {
        "rknn_toolkit2": toolkit,
        "ultralytics": pkg_version("ultralytics"),
        "torch": pkg_version("torch"),
        "onnx": pkg_version("onnx"),
        "onnxruntime": pkg_version("onnxruntime"),
        "numpy": pkg_version("numpy"),
        "opencv-python": pkg_version("opencv-python"),
    }
    contracts = []
    for weight_name, imgsz, out_name, task in JOBS:
        if args.only and task != ("segment" if args.only == "seg" else "depth"):
            continue
        weight = weights_dir / weight_name
        if not weight.is_file():
            raise SystemExit(f"missing weight: {weight}")
        t0 = time.time()
        model = YOLO(str(weight))
        exported_dir = Path(model.export(format="rknn", name="rk3588", imgsz=imgsz, quantize=16))
        rknn_file = next(exported_dir.rglob("*.rknn"))
        target = out_dir / out_name
        shutil.copy2(rknn_file, target)
        meta_src = exported_dir / "metadata.yaml"
        if meta_src.is_file():
            shutil.copy2(meta_src, out_dir / (target.stem + ".metadata.yaml"))
        contract = {
            "task": task,
            "weights": weight_name,
            "rknn": out_name,
            "rknn_bytes": target.stat().st_size,
            "imgsz": [imgsz, imgsz],
            "target_platform": "rk3588",
            "quantization": "fp16",
            "rknn_input": {"type": "UINT8", "layout": "NHWC", "pass_through": 0, "color": "RGB"},
            "onnx_input": {"type": "FLOAT32", "layout": "NCHW", "range": [0.0, 1.0], "color": "RGB"},
            "onnx_outputs": (
                {"detections": [1, 116, 8400], "prototypes": [1, 32, 160, 160]}
                if task == "segment"
                else {"depth": [1, 1, 768, 768]}
            ),
            "preprocess": (
                {"mode": "letterbox", "pad_value": 114, "note": "Ultralytics SegmentationPredictor"}
                if task == "segment"
                else {"mode": "stretch", "pad_value": None,
                      "note": "Ultralytics DepthPredictor.scale_fill=True"}
            ),
            "export_seconds": round(time.time() - t0, 1),
        }
        contracts.append(contract)
        print(f"exported {target} ({target.stat().st_size} bytes)")

    manifest = {"environment": env, "models": contracts}
    (out_dir / "export_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out_dir / 'export_manifest.json'}")


if __name__ == "__main__":
    main()
