#!/usr/bin/env python3
"""Measure single-context RSS delta on RK3588 with the standard RKNN API (seg-matrix, ticket 19).

The process baseline is sampled after importing rknn_ctypes (librknnrt loaded) and
before rknn_init, so the delta reflects the model context allocations (weights +
internal memory + runtime buffers).  Zero-copy latency is measured separately by
bench_rknn single; this script only records /proc RSS/HWM for the memory column.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN


def read_status_kb(key):
    with open("/proc/self/status") as fh:
        for line in fh:
            if line.startswith(key + ":"):
                return int(line.split()[1])
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--runs", type=int, default=50)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rss_import = read_status_kb("VmRSS")
    hwm_import = read_status_kb("VmHWM")
    t0 = time.time()
    rknn = RKNN(args.model)
    rss_init = read_status_kb("VmRSS")
    hwm_init = read_status_kb("VmHWM")
    img = np.zeros((1, args.imgsz, args.imgsz, 3), dtype=np.uint8)
    rknn.run(img)
    rss_run1 = read_status_kb("VmRSS")
    for _ in range(max(0, args.runs - 1)):
        rknn.run(img)
    rss_end = read_status_kb("VmRSS")
    hwm_end = read_status_kb("VmHWM")
    rknn.close()
    rss_close = read_status_kb("VmRSS")
    result = {
        "mode": "rss_standard_api",
        "model": args.model,
        "imgsz": args.imgsz,
        "runs": args.runs,
        "rss_kb": {
            "after_import": rss_import,
            "after_init": rss_init,
            "after_first_run": rss_run1,
            "after_runs": rss_end,
            "after_close": rss_close,
            "hwm_after_runs": hwm_end,
            "delta_init_kb": rss_init - rss_import,
            "delta_runs_kb": rss_end - rss_import,
            "hwm_delta_kb": hwm_end - hwm_import,
        },
        "seconds": round(time.time() - t0, 2),
    }
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
