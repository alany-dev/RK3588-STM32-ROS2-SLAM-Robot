#!/usr/bin/env python3
"""Export YOLO26 seg FP16 / pure-PTQ INT8 RKNN models (seg-matrix, ticket 19).

FP16: Ultralytics format=rknn quantize=16 (same path as the ticket-01 baseline).
INT8: full-graph ONNX -> RKNN-Toolkit2 build(do_quantization=True, auto_hybrid=False)
      with quantized_dtype=w8a8, quantized_algorithm=normal, quantized_method=channel
      and an explicit calibration list.  This keeps the detection decode and
      prototypes in the NPU graph (no tail.onnx / ONNX Runtime).

Usage:
  /home/yang/rknn232-venv/bin/python seg_matrix_export_rknn.py \
      --weights /home/yang/rknn232/weights/yolo26n-seg.pt --imgsz 640 \
      --mode both --calib-list /home/yang/rknn232/t19-seg/calib/calib_coco128_640_128/calib_list.txt \
      --out-dir /home/yang/rknn232/t19-seg/models --manifest /home/yang/rknn232/t19-seg/models/n-seg-640-coco128-128.manifest.json
"""
import argparse
import hashlib
import json
import shutil
import time
from importlib import metadata
from pathlib import Path


def pkg_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def onnx_io(onnx_path):
    import onnx

    m = onnx.load(str(onnx_path))
    def dims(v):
        return [d.dim_value or d.dim_param for d in v.type.tensor_type.shape.dim]
    return {
        "inputs": [{"name": i.name, "dims": dims(i)} for i in m.graph.input],
        "outputs": [{"name": o.name, "dims": dims(o)} for o in m.graph.output],
        "opset": [(x.domain, x.version) for x in m.opset_import],
    }


def export_fp16(weights, imgsz, out_dir, tag):
    from ultralytics import YOLO

    t0 = time.time()
    model = YOLO(str(weights))
    exported = Path(model.export(format="rknn", name="rk3588", imgsz=imgsz, quantize=16))
    rknn_file = next(exported.rglob("*.rknn"))
    target = out_dir / f"{tag}-fp16.rknn"
    shutil.copy2(rknn_file, target)
    meta = exported / "metadata.yaml"
    if meta.is_file():
        shutil.copy2(meta, target.with_suffix(".metadata.yaml"))
    return {
        "fp16_rknn": str(target),
        "fp16_rknn_sha256": sha256_file(target),
        "fp16_bytes": target.stat().st_size,
        "fp16_seconds": round(time.time() - t0, 1),
        "fp16_export": "ultralytics.format=rknn quantize=16",
        "fp16_metadata": str(target.with_suffix(".metadata.yaml")) if meta.is_file() else None,
    }


def split_detection_output(onnx_path, out_path):
    """Split the final detection Concat into boxes/scores/coeffs outputs.

    output0 = Concat([boxes(4), sigmoid(scores)(80), mask_coeffs(32)]) spans very different
    value ranges (boxes up to ~640, scores 0..1).  Quantised as one INT8 tensor the output
    scale is driven by the boxes, so all scores round to 0 (observed: max confidence 0.0).
    Exposing the three Concat inputs as separate graph outputs gives each its own output
    scale while the NPU still computes the full graph (only the final Concat becomes dead).
    """
    import onnx
    from onnx import TensorProto, helper

    m = onnx.load(str(onnx_path))
    g = m.graph
    det_out = None
    for o in g.output:
        dims = [d.dim_value for d in o.type.tensor_type.shape.dim]
        if len(dims) == 3 and dims[1] == 116:
            det_out = o
            break
    if det_out is None:
        raise SystemExit("could not find the [1,116,anchors] detection output in the ONNX graph")
    anchors = det_out.type.tensor_type.shape.dim[2].dim_value
    producer = {o: n for n in g.node for o in n.output}
    node = producer.get(det_out.name)
    if node is None or node.op_type != "Concat" or len(node.input) != 3:
        raise SystemExit(f"unexpected producer for {det_out.name}: {node.op_type if node else None}")
    new_outputs = []
    for name, alias, channels in zip(node.input, ("boxes", "scores", "coeffs"), (4, 80, 32)):
        g.node.append(helper.make_node("Identity", [name], [alias], name=f"seg_matrix_identity_{alias}"))
        new_outputs.append(helper.make_tensor_value_info(alias, TensorProto.FLOAT, [1, channels, anchors]))
    g.node.remove(node)
    remaining = [o for o in g.output if o.name != det_out.name]
    del g.output[:]
    for o in new_outputs + remaining:
        g.output.append(o)
    onnx.checker.check_model(m)
    onnx.save(m, str(out_path))
    return {"split_from": det_out.name, "split_inputs": list(node.input),
            "outputs": [o.name for o in g.output]}


def export_int8(weights, imgsz, out_dir, tag, calib_list, onnx_dir, split_outputs=False):
    import onnx
    from rknn.api import RKNN
    from ultralytics import YOLO

    toolkit = pkg_version("rknn-toolkit2")
    if toolkit is None:
        raise SystemExit("rknn-toolkit2 not installed in this environment")
    t0 = time.time()
    model = YOLO(str(weights))
    onnx_path = Path(model.export(format="onnx", imgsz=imgsz, opset=19, simplify=True))
    onnx.checker.check_model(onnx.load(str(onnx_path)))
    onnx_dir.mkdir(parents=True, exist_ok=True)
    onnx_keep = onnx_dir / f"{tag}.onnx"
    shutil.copy2(onnx_path, onnx_keep)
    split_info = None
    build_onnx = onnx_keep
    if split_outputs:
        build_onnx = onnx_dir / f"{tag}-split.onnx"
        split_info = split_detection_output(onnx_keep, build_onnx)
    io = onnx_io(build_onnx)
    rk = RKNN(verbose=False)
    cfg = {
        "mean_values": [[0, 0, 0]],
        "std_values": [[255, 255, 255]],
        "target_platform": "rk3588",
        "quantized_dtype": "w8a8",
        "quantized_algorithm": "normal",
        "quantized_method": "channel",
        "optimization_level": 3,
        "single_core_mode": False,
    }
    ret = rk.config(**cfg)
    if ret != 0:
        raise SystemExit(f"rknn.config failed: {ret}")
    ret = rk.load_onnx(model=str(build_onnx))
    if ret != 0:
        raise SystemExit(f"rknn.load_onnx failed: {ret}")
    ret = rk.build(do_quantization=True, dataset=str(calib_list), auto_hybrid=False, rknn_batch_size=1)
    if ret != 0:
        raise SystemExit(f"rknn.build failed: {ret}")
    target = out_dir / f"{tag}-int8.rknn"
    ret = rk.export_rknn(str(target))
    if ret != 0:
        raise SystemExit(f"rknn.export_rknn failed: {ret}")
    calib_text = Path(calib_list).read_text(encoding="utf-8")
    return {
        "int8_rknn": str(target),
        "int8_rknn_sha256": sha256_file(target),
        "int8_bytes": target.stat().st_size,
        "int8_seconds": round(time.time() - t0, 1),
        "int8_onnx": str(onnx_keep),
        "int8_onnx_sha256": sha256_file(onnx_keep),
        "int8_build_onnx": str(build_onnx),
        "int8_build_onnx_sha256": sha256_file(build_onnx),
        "int8_split_outputs": split_info,
        "int8_onnx_io": io,
        "int8_config": cfg,
        "int8_build": {"do_quantization": True, "auto_hybrid": False, "rknn_batch_size": 1},
        "calib_list": str(Path(calib_list).resolve()),
        "calib_list_sha256": sha256_file(calib_list),
        "calib_images": sum(1 for line in calib_text.splitlines() if line.strip()),
        "calib_first_line": calib_text.strip().splitlines()[0] if calib_text.strip() else "",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--imgsz", type=int, required=True)
    ap.add_argument("--mode", choices=["fp16", "int8", "both"], default="both")
    ap.add_argument("--calib-list", default="")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--onnx-dir", default="")
    ap.add_argument("--tag", required=True)
    ap.add_argument("--split-outputs", action="store_true", help="split detection concat into boxes/scores/coeffs outputs for INT8")
    ap.add_argument("--manifest", required=True)
    args = ap.parse_args()
    weights = Path(args.weights).expanduser().resolve()
    if not weights.is_file():
        raise SystemExit(f"missing weights: {weights}")
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    onnx_dir = Path(args.onnx_dir).expanduser().resolve() if args.onnx_dir else out_dir / "onnx"
    if args.mode in {"int8", "both"} and not args.calib_list:
        raise SystemExit("--calib-list required for int8")
    manifest = {
        "tag": args.tag,
        "weights": str(weights),
        "weights_sha256": sha256_file(weights),
        "imgsz": args.imgsz,
        "environment": {
            "rknn_toolkit2": pkg_version("rknn-toolkit2"),
            "ultralytics": pkg_version("ultralytics"),
            "torch": pkg_version("torch"),
            "onnx": pkg_version("onnx"),
            "onnxruntime": pkg_version("onnxruntime"),
            "numpy": pkg_version("numpy"),
            "opencv-python": pkg_version("opencv-python"),
            "python": __import__("sys").version.split()[0],
        },
        "weights_asset": "Ultralytics assets v8.4.0",
        "mode": args.mode,
        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    if args.mode in {"fp16", "both"}:
        manifest.update(export_fp16(weights, args.imgsz, out_dir, args.tag))
    if args.mode in {"int8", "both"}:
        manifest.update(export_int8(weights, args.imgsz, out_dir, args.tag, args.calib_list, onnx_dir, split_outputs=args.split_outputs))
    manifest_path = Path(args.manifest).expanduser().resolve()
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
