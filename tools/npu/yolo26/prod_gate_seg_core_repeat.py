#!/usr/bin/env python3
"""Repeat the 5-frame seg production run per core mask and compare each frame's
native output against the fresh single-frame, standard-API-verified output."""
import argparse
import json
import os
import subprocess

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--cwd", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--list", required=True)
    ap.add_argument("--work-root", required=True)
    ap.add_argument("--single-dir", required=True)
    ap.add_argument("--cores", default="0,1,2,4,7")
    ap.add_argument("--reps", type=int, default=2)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    names = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                names.append(line.split("\t", 1)[0])
    single = {n: np.fromfile(os.path.join(args.single_dir, n, "out0.bin"), dtype=np.uint16)
              for n in names}
    result = {}
    for core in [int(x) for x in args.cores.split(",") if x.strip()]:
        rows = []
        for rep in range(args.reps):
            out_dir = os.path.join(args.work_root, f"core_{core}", str(rep))
            os.makedirs(out_dir, exist_ok=True)
            inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                     f"--list {args.list} --out-dir {out_dir} --meta {out_dir}/meta.jsonl "
                     f"--core {core}")
            subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                           check=True, capture_output=True, text=True)
            for i, n in enumerate(names):
                got = np.fromfile(os.path.join(out_dir, f"{n}_out0.bin"), dtype=np.uint16)
                rows.append({"rep": rep, "name": n,
                             "exact_frac": float(np.mean(got == single[n]))})
        result[str(core)] = {
            "frames": len(rows),
            "clean_frames": int(sum(r["exact_frac"] == 1.0 for r in rows)),
            "min_exact_frac": float(min(r["exact_frac"] for r in rows)),
            "rows": rows,
        }
        print(core, json.dumps({k: v for k, v in result[str(core)].items() if k != "rows"}), flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)


if __name__ == "__main__":
    main()