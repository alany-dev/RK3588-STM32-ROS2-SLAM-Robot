#!/usr/bin/env python3
"""Run the real production RknnModelExecutor one frame per fresh process and compare
with the verified single-frame RGA reference + standard API."""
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
    ap.add_argument("--single-dir", required=True)
    ap.add_argument("--work-root", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(tuple(line.split("\t", 1)))
    os.makedirs(args.work_root, exist_ok=True)
    result = {}
    for name, nv_path in rows:
        out_dir = os.path.join(args.work_root, name)
        os.makedirs(out_dir, exist_ok=True)
        one_list = os.path.join(out_dir, "list.txt")
        with open(one_list, "w", encoding="utf-8") as fh:
            fh.write(f"{name}\t{nv_path}\n")
        inner = (f"cd {args.cwd} && {args.bin} --model {args.model} "
                 f"--list {one_list} --out-dir {out_dir} --meta {out_dir}/meta.jsonl")
        subprocess.run(["flock", "/tmp/t19_npu.lock", "-c", inner],
                       check=True, capture_output=True, text=True)
        item = {}
        for idx, kind in ((0, "det"), (1, "proto")):
            got = np.fromfile(os.path.join(out_dir, f"{name}_out{idx}.bin"), dtype=np.uint16)
            ref = np.fromfile(os.path.join(args.single_dir, name, f"out{idx}.bin"),
                              dtype=np.uint16)
            item[kind] = {"exact": bool(np.array_equal(got, ref)),
                          "exact_fraction": float(np.mean(got == ref))}
        result[name] = item
        print(name, json.dumps(item), flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)


if __name__ == "__main__":
    main()