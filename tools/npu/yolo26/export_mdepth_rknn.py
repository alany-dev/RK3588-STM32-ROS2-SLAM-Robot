#!/usr/bin/env python3
"""Export YOLO26m-depth (768) FP16 / INT8 RKNN models for RK3588.

FP16 uses Ultralytics RKNN export. INT8 uses the same ONNX graph and RKNN-Toolkit2
build(do_quantization=True, auto_hybrid=True) with an explicit calibration image list
(Ultralytics' INT8 RKNN export applies the same config/build options).

Usage:
  python3 export_mdepth_rknn.py --weights ~/rknn232/weights/yolo26m-depth.pt \
      --out-dir /tmp/mdepth --calib-list /tmp/calib32.txt --mode both
"""
import argparse
import glob
import json
import shutil
import time
from importlib import metadata
from pathlib import Path

from packaging.version import Version


def pkg_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def export_fp16(weights, out_dir):
    from ultralytics import YOLO

    t0 = time.time()
    model = YOLO(str(weights))
    exported = Path(model.export(format="rknn", name="rk3588", imgsz=768, quantize=16))
    rknn_file = next(exported.rglob("*.rknn"))
    target = out_dir / "yolo26m-depth-fp16-rk3588.rknn"
    shutil.copy2(rknn_file, target)
    meta = exported / "metadata.yaml"
    if meta.is_file():
        shutil.copy2(meta, out_dir / "yolo26m-depth-fp16-rk3588.metadata.yaml")
    return {"fp16_rknn": target.name, "fp16_bytes": target.stat().st_size,
            "fp16_seconds": round(time.time() - t0, 1)}


def export_int8(weights, out_dir, calib_list):
    import onnx
    from rknn.api import RKNN
    from ultralytics import YOLO

    toolkit = pkg_version("rknn-toolkit2")
    if toolkit is None or not (Version("2.3.2") <= Version(toolkit) < Version("2.5")):
        raise SystemExit(f"rknn-toolkit2 2.3.2..<2.5 required, found {toolkit}")
    t0 = time.time()
    model = YOLO(str(weights))
    onnx_path = Path(model.export(format="onnx", imgsz=768, opset=19, simplify=True))
    onnx.checker.check_model(onnx.load(str(onnx_path)))
    rk = RKNN(verbose=False)
    ret = rk.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                    target_platform="rk3588", auto_hybrid_cos_thresh=0.999)
    if ret != 0:
        raise SystemExit(f"rknn.config failed: {ret}")
    ret = rk.load_onnx(model=str(onnx_path))
    if ret != 0:
        raise SystemExit(f"rknn.load_onnx failed: {ret}")
    ret = rk.build(do_quantization=True, dataset=str(calib_list), auto_hybrid=True, rknn_batch_size=1)
    if ret != 0:
        raise SystemExit(f"rknn.build failed: {ret}")
    target = out_dir / "yolo26m-depth-int8-rk3588.rknn"
    ret = rk.export_rknn(str(target))
    if ret != 0:
        raise SystemExit(f"rknn.export_rknn failed: {ret}")
    return {"int8_rknn": target.name, "int8_bytes": target.stat().st_size,
            "int8_seconds": round(time.time() - t0, 1),
            "calibration_images": sum(1 for line in open(calib_list) if line.strip())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--calib-list", default="")
    ap.add_argument("--mode", choices=["fp16", "int8", "both"], default="both")
    args = ap.parse_args()
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    weights = Path(args.weights).expanduser().resolve()
    if not weights.is_file():
        raise SystemExit(f"missing weights: {weights}")
    if args.mode in {"int8", "both"} and not args.calib_list:
        raise SystemExit("--calib-list required for int8")
    manifest = {
        "weights": weights.name,
        "environment": {"rknn_toolkit2": pkg_version("rknn-toolkit2"),
                        "ultralytics": pkg_version("ultralytics"),
                        "torch": pkg_version("torch")},
    }
    if args.mode in {"fp16", "both"}:
        manifest.update(export_fp16(weights, out_dir))
    if args.mode in {"int8", "both"}:
        manifest.update(export_int8(weights, out_dir, args.calib_list))
    (out_dir / "mdepth_export_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
