#!/usr/bin/env python3
"""depth-matrix exporter: YOLO26 depth FP16 / pure PTQ INT8 RKNN models for RK3588.

Builds one RKNN model per invocation and records a manifest with SHAs, input size,
Resize variant and calibration list. Supports rectangular inputs (imgsz H W) and
patching the three linear Resize ops in the depth head to nearest.

Usage:
  python3 depth_matrix_export.py --weights yolo26n-depth.pt --imgsz 768 768 \
      --name n_depth_768_stretch_int8_c32_nyu --mode int8 \
      --calib-list calib_nyu_train32.txt --out-dir /home/yang/rknn232/t19-depth/models
"""
import argparse, hashlib, json, os, shutil, sys, time
from importlib import metadata
from pathlib import Path

import numpy as np


def pkgv(n):
    try:
        return metadata.version(n)
    except metadata.PackageNotFoundError:
        return None


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def export_onnx(weights, out_dir, H, W, tag):
    """Export ONNX from a private copy of the .pt so shared weights dir is untouched."""
    from ultralytics import YOLO
    # One private directory per build name: Ultralytics writes the ONNX next to the .pt,
    # so concurrent builds sharing a pt dir corrupt each other's export.
    pt_dir = out_dir / "pt" / tag
    pt_dir.mkdir(parents=True, exist_ok=True)
    local_pt = pt_dir / (Path(weights).stem + ".pt")
    if not local_pt.exists() or sha256(local_pt) != sha256(weights):
        shutil.copy2(weights, local_pt)
    model = YOLO(str(local_pt))
    imgsz = [H, W] if H != W else H
    exported = Path(model.export(format="onnx", imgsz=imgsz, opset=19, simplify=True))
    target = out_dir / "onnx" / f"{tag}.onnx"
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(exported, target)
    return target


def patch_resize(src_onnx, dst_onnx, nodes, variant):
    """Set Resize nodes to mode=nearest/asymmetric/floor (drop cubic coeff)."""
    import onnx
    m = onnx.load(str(src_onnx))
    hit = []
    for n in m.graph.node:
        if n.op_type == "Resize" and n.name in nodes:
            for a in list(n.attribute):
                if a.name == "mode":
                    a.s = b"nearest"
                elif a.name == "coordinate_transformation_mode":
                    a.s = b"asymmetric"
                elif a.name == "nearest_mode":
                    a.s = b"floor"
                elif a.name == "cubic_coeff_a":
                    n.attribute.remove(a)
            hit.append(n.name)
    missing = set(nodes) - set(hit)
    if missing:
        raise SystemExit(f"Resize nodes not found: {sorted(missing)}")
    onnx.checker.check_model(m)
    onnx.save(m, str(dst_onnx))
    return hit


def build_rknn(onnx_path, out_dir, name, mode, calib_list, H, W):
    from rknn.api import RKNN
    rk = RKNN(verbose=False)
    kw = dict(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
              target_platform="rk3588", optimization_level=3)
    if mode == "int8":
        kw.update(quantized_dtype="w8a8", quantized_algorithm="normal",
                  quantized_method="channel")
    ret = rk.config(**kw)
    if ret != 0:
        raise SystemExit(f"rknn.config failed: {ret}")
    ret = rk.load_onnx(model=str(onnx_path))
    if ret != 0:
        raise SystemExit(f"rknn.load_onnx failed: {ret}")
    if mode == "fp16":
        ret = rk.build(do_quantization=False)
    else:
        if not calib_list:
            raise SystemExit("int8 requires --calib-list")
        ret = rk.build(do_quantization=True, dataset=str(calib_list),
                       auto_hybrid=False, rknn_batch_size=1)
    if ret != 0:
        raise SystemExit(f"rknn.build failed: {ret}")
    target = out_dir / f"{name}.rknn"
    ret = rk.export_rknn(str(target))
    if ret != 0:
        raise SystemExit(f"rknn.export_rknn failed: {ret}")
    try:
        rk.release()
    except Exception:
        pass
    return target


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="")
    ap.add_argument("--imgsz", nargs=2, type=int, default=[768, 768], metavar=("H", "W"))
    ap.add_argument("--name", required=True)
    ap.add_argument("--mode", choices=["fp16", "int8"], required=True)
    ap.add_argument("--calib-list", default="")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--onnx", default="", help="reuse an ONNX file instead of exporting")
    ap.add_argument("--resize-variant", choices=["original", "nearest_features", "nearest_all"], default="original")
    ap.add_argument("--manifest", default="")
    args = ap.parse_args()
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    H, W = args.imgsz
    t0 = time.time()
    onnx_path = Path(args.onnx).expanduser().resolve() if args.onnx else None
    onnx_variant = None
    if onnx_path is None:
        if not args.weights:
            raise SystemExit("need --weights or --onnx")
        onnx_path = export_onnx(args.weights, out_dir, H, W, args.name)
        onnx_variant = onnx_path
    if args.resize_variant != "original":
        nodes = ["/model.23/Resize", "/model.23/Resize_1"]
        if args.resize_variant == "nearest_all":
            nodes.append("/model.23/Resize_2")
        patched = out_dir / "onnx" / f"{args.name}.onnx"
        patched.parent.mkdir(parents=True, exist_ok=True)
        patch_resize(onnx_path, patched, nodes, args.resize_variant)
        onnx_variant = patched
        onnx_path = onnx_path
    build_onnx = onnx_variant if onnx_variant is not None else onnx_path
    t1 = time.time()
    rknn_path = build_rknn(build_onnx, out_dir, args.name, args.mode, args.calib_list, H, W)
    t2 = time.time()
    manifest = {
        "name": args.name, "mode": args.mode, "imgsz": [H, W],
        "resize_variant": args.resize_variant,
        "weights": str(args.weights) if args.weights else "",
        "onnx": str(build_onnx), "onnx_sha256": sha256(build_onnx),
        "rknn": str(rknn_path), "rknn_sha256": sha256(rknn_path),
        "rknn_bytes": rknn_path.stat().st_size,
        "calib_list": str(args.calib_list) if args.calib_list else "",
        "calib_images": sum(1 for l in open(args.calib_list) if l.strip()) if args.calib_list else 0,
        "calib_sha256": sha256(args.calib_list) if args.calib_list else "",
        "env": {"rknn_toolkit2": pkgv("rknn-toolkit2"), "ultralytics": pkgv("ultralytics"),
                "torch": pkgv("torch"), "onnx": pkgv("onnx")},
        "ckpt_config": {"mean": [[0,0,0]], "std": [[255,255,255]],
                        "quantized_dtype": "w8a8" if args.mode == "int8" else "fp16",
                        "quantized_algorithm": "normal", "quantized_method": "channel",
                        "auto_hybrid": False, "optimization_level": 3,
                        "target_platform": "rk3588"},
        "seconds": {"export": round(t1 - t0, 1), "build": round(t2 - t1, 1)},
    }
    if args.weights:
        manifest["weights_sha256"] = sha256(args.weights)
    mp = Path(args.manifest) if args.manifest else out_dir / f"{args.name}.manifest.json"
    mp.parent.mkdir(parents=True, exist_ok=True)
    mp.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(manifest, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
