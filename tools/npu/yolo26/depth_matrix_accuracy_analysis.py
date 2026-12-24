#!/usr/bin/env python3
"""Run RKNN accuracy_analysis on a pure-PTQ INT8 n/s/m-depth ONNX build (sensitivity probe).

Builds the INT8 model with the same config as depth_matrix_export.py, then calls
rk.accuracy_analysis on one input image and writes the toolkit error report into --out-dir.
Usage: python3 depth_matrix_accuracy_analysis.py --onnx M.onnx --calib-list L.txt \
        --image img.jpg --out-dir DIR
"""
import argparse, json, time
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--calib-list", required=True)
    ap.add_argument("--image", required=True)
    ap.add_argument("--out-dir", required=True)
    args = ap.parse_args()
    from rknn.api import RKNN
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    rk = RKNN(verbose=False)
    ret = rk.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                    target_platform="rk3588", optimization_level=3,
                    quantized_dtype="w8a8", quantized_algorithm="normal",
                    quantized_method="channel")
    if ret != 0:
        raise SystemExit(f"config failed: {ret}")
    if rk.load_onnx(model=args.onnx) != 0:
        raise SystemExit("load_onnx failed")
    if rk.build(do_quantization=True, dataset=args.calib_list, auto_hybrid=False,
                rknn_batch_size=1) != 0:
        raise SystemExit("build failed")
    t_build = time.time()
    ret = rk.accuracy_analysis(inputs=[args.image], output_dir=str(out_dir))
    info = {"onnx": args.onnx, "calib_list": args.calib_list, "image": args.image,
            "ret": int(ret), "build_seconds": round(t_build - t0, 1),
            "analysis_seconds": round(time.time() - t_build, 1),
            "out_dir": str(out_dir)}
    (out_dir / "run_info.json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps(info, indent=2))
    try:
        rk.release()
    except Exception:
        pass


if __name__ == "__main__":
    main()
