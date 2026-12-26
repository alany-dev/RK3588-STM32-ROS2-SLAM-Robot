#!/usr/bin/env python3
"""Multi-frame seg cache test: core mask x dma-buf NV12 source."""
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
    ap.add_argument("--reps", type=int, default=3)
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
    for core in [0, 7]:
        for dma in [False, True]:
            key = f"core{core}_dmabuf{int(dma)}"
            rows = []
            for rep in range(args.reps):
                out_dir = os.path.join(args.work_root, key, str(rep))
                os.makedirs(out_dir, exist_ok=True)
                flags = ["--mode", "fill_once", "--no-input-dump", "--core", str(core)]
                if dma:
                    flags.append("--src-dmabuf")
                inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                         f"--list {args.list} --out-dir {out_dir} " + " ".join(flags))
                subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                               check=True, capture_output=True, text=True)
                for i, n in enumerate(names):
                    got = np.fromfile(os.path.join(out_dir, f"{i}_{n}_out0.bin"),
                                      dtype=np.uint16)
                    rows.append({"rep": rep, "name": n,
                                 "exact_frac": float(np.mean(got == single[n]))})
            result[key] = {
                "frames": len(rows),
                "clean_frames": int(sum(r["exact_frac"] == 1.0 for r in rows)),
                "min_exact_frac": float(min(r["exact_frac"] for r in rows)),
                "rows": rows,
            }
            print(key, json.dumps({k: v for k, v in result[key].items() if k != "rows"}), flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)


if __name__ == "__main__":
    main()