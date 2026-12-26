#!/usr/bin/env python3
"""Repeat multi-frame seg sequences and count frames whose native output differs from
the fresh single-frame, standard-API-verified output (cache/IO state check)."""
import argparse
import json
import os
import shutil
import subprocess
import sys

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--cwd", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--work-root", required=True)
    ap.add_argument("--single-dir", required=True)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--modes", default="base,input,output,both")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    names = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                names.append(line.split("\t", 1)[0])
    single = {}
    for n in names:
        single[n] = np.fromfile(os.path.join(args.single_dir, n, "out0.bin"), dtype=np.uint16)
    results = {}
    for mode in args.modes.split(","):
        flags = []
        if mode in ("input", "both"):
            flags.append("--sync-input")
        if mode in ("output", "both"):
            flags.append("--sync-output")
        rows = []
        for rep in range(args.reps):
            out_dir = os.path.join(args.work_root, mode, str(rep))
            os.makedirs(out_dir, exist_ok=True)
            inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                     f"--list {args.list} --out-dir {out_dir} --mode fill_once "
                     + " ".join(flags))
            subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                           check=True, capture_output=True, text=True)
            for i, n in enumerate(names):
                got = np.fromfile(os.path.join(out_dir, f"{i}_{n}_out0.bin"), dtype=np.uint16)
                diff = got != single[n]
                rows.append({
                    "rep": rep, "name": n,
                    "clean": bool(not np.any(diff)),
                    "dirty_frac": float(np.mean(diff)),
                })
        results[mode] = {
            "frames": len(rows),
            "clean_frames": int(sum(r["clean"] for r in rows)),
            "dirty_frames": int(sum(not r["clean"] for r in rows)),
            "dirty_frac_max": float(max((r["dirty_frac"] for r in rows), default=0.0)),
            "dirty_frames_detail": [r for r in rows if not r["clean"]],
        }
        print(mode, json.dumps({k: v for k, v in results[mode].items() if k != "dirty_frames_detail"}), flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(results, fh, indent=2)


if __name__ == "__main__":
    main()