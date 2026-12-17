#!/usr/bin/env python3
"""YOLOv8n CPU vs NPU benchmark — onnxruntime CPU inference on RK3588.

Requires: pip3 install onnxruntime
Usage:  python3 bench_cpu.py
"""
import os
import time
import numpy as np
import onnxruntime as ort

MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     "yolov8n_rknn_model_zoo.onnx")

def main():
    print(f"Loading: {MODEL}")
    sess = ort.InferenceSession(MODEL, providers=['CPUExecutionProvider'])
    input_name = sess.get_inputs()[0].name
    input_shape = sess.get_inputs()[0].shape
    print(f"  Input: {input_name} {input_shape}")

    # Warmup
    dummy = np.random.randint(0, 256, (1, 3, 640, 640)).astype(np.float32) / 255.0
    for _ in range(3):
        sess.run(None, {input_name: dummy})

    # Benchmark
    n_runs = 20
    times = []
    for _ in range(n_runs):
        t0 = time.perf_counter()
        sess.run(None, {input_name: dummy})
        times.append(time.perf_counter() - t0)

    avg = np.mean(times) * 1000
    std = np.std(times) * 1000
    fps = 1000.0 / avg
    print(f"\nCPU (onnxruntime): {avg:.0f} ms +-{std:.0f} ms  -> {fps:.1f} FPS")
    print("NPU latency: run robot_ai/object_detector_node on the RK3588 board;")
    print("the detector logs its per-frame inference time.")

if __name__ == "__main__":
    main()
