#!/usr/bin/env python3
"""Convert the RKNN Model Zoo YOLOv8n ONNX to an RK3588 RKNN model.

The ROS detector (app/src/robot_ai) expects the RKNN Model Zoo optimized
ONNX, whose graph exposes nine raw head tensors (3 scales x {box, class,
score_sum}).  A stock Ultralytics export has one [1, 84, 8400] output and is
not compatible with robot_ai's yolo_postprocess.cpp.  This script validates the
contract before invoking RKNN-Toolkit2 so a wrong ONNX fails immediately.

Source of the expected ONNX (v2.3.0):
  https://ftrg.zbox.filez.com/v2/delivery/data/95f00b0fc900458ba134f8b180b3f7a1/examples/yolov8/yolov8n.onnx

Requires RKNN-Toolkit2 2.3.0 (x86_64) and matching librknnrt 2.3.0 on the
RK3588 target.  FP16 needs no calibration data.  INT8 requires a representative
calibration image list (--int8 --dataset <txt>).

Usage:
    cd tools/npu
    python3 convert_yolov8_to_rknn.py
    python3 convert_yolov8_to_rknn.py --onnx yolov8n_rknn_model_zoo.onnx \\
        --output yolov8n_fp16_rk3588.rknn
"""

import argparse
import hashlib
import os
import sys

import numpy as np

from rknn.api import RKNN

MODEL_DIR = "../../app/src/robot_ai/model"

EXPECTED_INPUT_SHAPE = (1, 3, 640, 640)
EXPECTED_OUTPUT_SHAPES = (
    (1, 64, 80, 80), (1, 80, 80, 80), (1, 1, 80, 80),
    (1, 64, 40, 40), (1, 80, 40, 40), (1, 1, 40, 40),
    (1, 64, 20, 20), (1, 80, 20, 20), (1, 1, 20, 20),
)


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--int8", action="store_true",
                   help="INT8 quantized (needs calibration dataset)")
    p.add_argument("--dataset", default=None,
                   help="Calibration dataset file for INT8")
    p.add_argument("--onnx", default="yolov8n_rknn_model_zoo.onnx")
    p.add_argument("--output", default=None)
    return p.parse_args()


def validate_onnx_contract(onnx_path):
    """Reject stock Ultralytics exports before spending time in RKNN build."""
    import onnx

    model = onnx.load(onnx_path, load_external_data=False)
    inputs = model.graph.input
    outputs = model.graph.output
    if len(inputs) != 1:
        sys.exit(f"Expected exactly 1 ONNX input, got {len(inputs)}: {onnx_path}")

    in_shape = tuple(d.dim_value for d in inputs[0].type.tensor_type.shape.dim)
    if in_shape != EXPECTED_INPUT_SHAPE:
        sys.exit(f"Unexpected ONNX input shape {in_shape}; "
                 f"expected {EXPECTED_INPUT_SHAPE}")

    out_shapes = tuple(
        tuple(d.dim_value for d in o.type.tensor_type.shape.dim)
        for o in outputs)
    if out_shapes != EXPECTED_OUTPUT_SHAPES:
        sys.exit(
            "ONNX outputs do not match the RKNN Model Zoo YOLOv8n contract "
            f"(got {len(out_shapes)} outputs: {out_shapes}).\n"
            "This looks like a stock Ultralytics export. Download the "
            "optimized ONNX from the URL in this script's docstring and pass "
            "it with --onnx.")

    print(f"  ONNX input : {inputs[0].name} {in_shape}")
    for o, shape in zip(outputs, out_shapes):
        print(f"  ONNX output: {o.name} {shape}")


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    args = parse_args()
    onnx_path = args.onnx
    if args.output:
        rknn_path = args.output
    else:
        tag = "int8" if args.int8 else "fp16"
        rknn_path = f"yolov8n_{tag}_rk3588.rknn"

    if not os.path.exists(onnx_path):
        sys.exit(f"ONNX not found: {onnx_path}")

    if args.int8 and not args.dataset:
        sys.exit("--int8 requires --dataset <calibration image list>")
    if args.int8 and not os.path.exists(args.dataset):
        sys.exit(f"Calibration dataset not found: {args.dataset}")

    print(f"\n[0/5] Validating ONNX contract: {onnx_path}")
    validate_onnx_contract(onnx_path)

    rknn = RKNN(verbose=True)

    # ── Step 1: Config ────────────────────────────────────────
    print(f"\n[1/5] Configuring RKNN (target=rk3588)")
    rknn.config(
        mean_values=[[0, 0, 0]],
        std_values=[[255, 255, 255]],
        target_platform="rk3588",
    )

    # ── Step 2: Load ONNX ────────────────────────────────────
    print(f"\n[2/5] Loading ONNX: {onnx_path}")
    ret = rknn.load_onnx(model=onnx_path)
    if ret != 0:
        sys.exit(f"load_onnx failed: {ret}")

    # ── Step 3: Build RKNN ───────────────────────────────────
    quant = "INT8" if args.int8 else "FP16"
    print(f"\n[3/5] Building RKNN ({quant})")
    ret = rknn.build(
        do_quantization=args.int8,
        dataset=args.dataset if args.int8 else None,
    )
    if ret != 0:
        sys.exit(f"build failed: {ret}")

    # ── Step 4: Export ───────────────────────────────────────
    print(f"\n[4/5] Exporting RKNN → {rknn_path}")
    ret = rknn.export_rknn(rknn_path)
    if ret != 0:
        sys.exit(f"export_rknn failed: {ret}")
    size_kb = os.path.getsize(rknn_path) / 1024
    print(f"  Size: {size_kb:.1f} KB")
    print(f"  SHA256: {sha256_file(rknn_path)}")

    # ── Step 5: Sanity check (PC sim) ────────────────────────
    print("\n[5/5] Sanity check — PC simulation inference")
    ret = rknn.init_runtime()
    if ret != 0:
        sys.exit(f"init_runtime failed: {ret}")

    dummy = np.random.randint(0, 256, (1, 640, 640, 3), dtype=np.uint8)
    outputs = rknn.inference(inputs=[dummy])
    print(f"  Input:  {dummy.shape} {dummy.dtype}")
    for i, o in enumerate(outputs):
        print(f"  Output[{i}]: {o.shape} {o.dtype}")

    rknn.release()
    print(f"\nDone → {rknn_path}")
    print(f"Next: cp {rknn_path} {MODEL_DIR}/")
    print(f"      then deploy to RK3588 with v2.3.0 librknnrt.so")


if __name__ == "__main__":
    main()
