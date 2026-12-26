#!/usr/bin/env python3
"""Depth determinism check: production multi-frame output vs fresh-process single frame.

Runs prod_gate_depth for one frame per fresh process and compares the raw INT8
tensor with the multi-frame run's bin for the same frame.  Detects cache/IO
state carried between frames in the zero-copy RKNN path.
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--cwd", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--indices", default="1,2,3")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    names = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                names.append(line.split("\t", 1)[0])
    indices = [int(x) for x in args.indices.split(",") if x.strip()]
    os.makedirs(args.out_dir, exist_ok=True)
    rows = []
    for i in indices:
        name = names[i]
        meta = os.path.join(args.out_dir, f"meta_{i}.jsonl")
        inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                 f"--list {args.list} --out-dir {args.out_dir} --meta {meta} "
                 f"--start {i} --end {i + 1}")
        subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                       check=True, capture_output=True, text=True)
        full = np.fromfile(os.path.join(args.prod_dir, name + ".bin"), dtype=np.int8)
        single = np.fromfile(os.path.join(args.out_dir, name + ".bin"), dtype=np.int8)
        d = full.astype(np.int16) - single.astype(np.int16)
        row = {
            "name": name,
            "index": i,
            "exact": bool(np.array_equal(full, single)),
            "diff_elems": int(np.count_nonzero(d)),
            "max_abs_q": int(np.max(np.abs(d))) if d.size else 0,
            "mean_abs_q": float(np.mean(np.abs(d))) if d.size else 0.0,
            "diff_frac": float(np.mean(d != 0)) if d.size else 0.0,
        }
        rows.append(row)
        print(json.dumps(row), flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump({"frames": rows, "frames_differing": sum(not r["exact"] for r in rows)}, fh, indent=2)


if __name__ == "__main__":
    main()