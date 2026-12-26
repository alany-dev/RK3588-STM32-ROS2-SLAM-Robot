#!/usr/bin/env python3
"""Seg production-path closure: multi-frame vs fresh single-frame after the RKNN
memory-sync fix.  Runs the real prod_gate_seg (production RknnModelExecutor)
once per fixture in a fresh process, then repeats a 5-frame sequence and
compares every frame's det/proto FP16 output bit-for-bit with the single-frame
result."""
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
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--cores", default="0,7")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(tuple(line.split("\t", 1)))
    names = [r[0] for r in rows]
    os.makedirs(args.work_root, exist_ok=True)
    single_dir = os.path.join(args.work_root, "single")
    single = {}
    for name, nv_path in rows:
        out_dir = os.path.join(single_dir, name)
        os.makedirs(out_dir, exist_ok=True)
        one_list = os.path.join(out_dir, "list.txt")
        with open(one_list, "w", encoding="utf-8") as fh:
            fh.write(f"{name}\t{nv_path}\n")
        inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                 f"--list {one_list} --out-dir {out_dir} --meta {out_dir}/meta.jsonl")
        subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                       check=True, capture_output=True, text=True)
        single[name] = [
            np.fromfile(os.path.join(out_dir, f"{name}_out{i}.bin"), dtype=np.uint16)
            for i in (0, 1)
        ]
    result = {"single_frames": len(rows), "cores": {}}
    for core in [int(x) for x in args.cores.split(",") if x.strip()]:
        seq_rows = []
        for rep in range(args.reps):
            out_dir = os.path.join(args.work_root, "seq", f"core{core}", str(rep))
            os.makedirs(out_dir, exist_ok=True)
            inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                     f"--list {args.list} --out-dir {out_dir} "
                     f"--meta {out_dir}/meta.jsonl --core {core}")
            subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                           check=True, capture_output=True, text=True)
            for name in names:
                got = [np.fromfile(os.path.join(out_dir, f"{name}_out{i}.bin"),
                                   dtype=np.uint16) for i in (0, 1)]
                seq_rows.append({
                    "rep": rep, "name": name,
                    "det_exact": bool(np.array_equal(got[0], single[name][0])),
                    "proto_exact": bool(np.array_equal(got[1], single[name][1])),
                    "det_exact_frac": float(np.mean(got[0] == single[name][0])),
                    "proto_exact_frac": float(np.mean(got[1] == single[name][1])),
                })
        result["cores"][str(core)] = {
            "frames": len(seq_rows),
            "clean_frames": int(sum(r["det_exact"] and r["proto_exact"] for r in seq_rows)),
            "det_clean": int(sum(r["det_exact"] for r in seq_rows)),
            "proto_clean": int(sum(r["proto_exact"] for r in seq_rows)),
            "min_det_exact_frac": float(min(r["det_exact_frac"] for r in seq_rows)),
            "min_proto_exact_frac": float(min(r["proto_exact_frac"] for r in seq_rows)),
            "rows": seq_rows,
        }
        print(core, json.dumps({k: v for k, v in result["cores"][str(core)].items() if k != "rows"}),
              flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)


if __name__ == "__main__":
    main()