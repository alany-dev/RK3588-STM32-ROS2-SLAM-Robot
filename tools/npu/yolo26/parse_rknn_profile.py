#!/usr/bin/env python3
"""Parse RKNN_LOG_LEVEL=4 per-layer profile logs into CSV.

Usage:
  RKNN_LOG_LEVEL=4 ./bench_rknn single --model M --core 0 --runs 1 --warmup 1 > seg.log 2>&1
  python3 parse_rknn_profile.py seg.log --prefix seg_fp16

Outputs:
  <prefix>_ops.csv     one row per op type (CPUTime/NPUTime/TotalTime/TimeRatio)
  <prefix>_layers.csv  one row per layer (ID/OpType/DataType/Target/shapes/time/FullName)

The parser takes the LAST inference block in the log (the last summary and the
per-layer table immediately before it), so warmup runs do not contaminate the
result.
"""
from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path

TIMESTAMP = r"D RKNN: \[[^\]]+\]\s+"


def parse_log(path: Path):
    lines = path.read_text(errors="replace").splitlines()

    summary_headers = [
        i for i, line in enumerate(lines) if "OpType             CallNumber" in line
    ]
    if not summary_headers:
        raise SystemExit(f"no per-op summary found in {path}")
    si = summary_headers[-1]

    ops = []
    for line in lines[si + 2 :]:
        if "Total" in line or line.rstrip().endswith("-----"):
            break
        m = re.match(
            TIMESTAMP
            + r"(\S+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+([\d.]+)%",
            line,
        )
        if m:
            ops.append(
                {
                    "OpType": m.group(1),
                    "CallNumber": int(m.group(2)),
                    "CPUTime_us": int(m.group(3)),
                    "GPUTime_us": int(m.group(4)),
                    "NPUTime_us": int(m.group(5)),
                    "TotalTime_us": int(m.group(6)),
                    "TimeRatio_pct": float(m.group(7)),
                }
            )

    layer_headers = [
        i for i, line in enumerate(lines) if "ID   OpType" in line and i < si
    ]
    if not layer_headers:
        raise SystemExit(f"no per-layer table found in {path}")
    li = layer_headers[-1]

    layers = []
    for line in lines[li + 2 :]:
        if "OpType             CallNumber" in line or line.rstrip().endswith("-----"):
            break
        if "Total" in line:
            break
        m = re.match(
            TIMESTAMP
            + r"(\d+)\s+(\S+)\s+(\S+)\s+(CPU|NPU|GPU)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\d+)\s+(.*)$",
            line,
        )
        if not m:
            continue
        rest = m.group(9).split()
        # InputOperator has no MacUsage column; detect by the first field containing '%'.
        mac = workload = rw = ""
        fullname = rest[-1] if rest else ""
        if rest and "%" in rest[0]:
            workload = rest[0] if len(rest) > 0 else ""
            rw = rest[1] if len(rest) > 1 else ""
        else:
            mac = rest[0] if len(rest) > 0 else ""
            workload = rest[1] if len(rest) > 1 else ""
            rw = rest[2] if len(rest) > 2 else ""
        layers.append(
            {
                "ID": int(m.group(1)),
                "OpType": m.group(2),
                "DataType": m.group(3),
                "Target": m.group(4),
                "InputShape": m.group(5),
                "OutputShape": m.group(6),
                "Cycles": m.group(7),
                "Time_us": int(m.group(8)),
                "MacUsage": mac,
                "WorkLoad": workload,
                "RW_KB": rw,
                "FullName": fullname,
            }
        )
    return ops, layers


def write_csv(path: Path, rows, fieldnames):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    parser.add_argument("--prefix", required=True, help="output prefix, e.g. seg_fp16")
    args = parser.parse_args()

    ops, layers = parse_log(args.log)
    write_csv(
        Path(f"{args.prefix}_ops.csv"),
        ops,
        ["OpType", "CallNumber", "CPUTime_us", "GPUTime_us", "NPUTime_us", "TotalTime_us", "TimeRatio_pct"],
    )
    write_csv(
        Path(f"{args.prefix}_layers.csv"),
        layers,
        ["ID", "OpType", "DataType", "Target", "InputShape", "OutputShape", "Cycles", "Time_us", "MacUsage", "WorkLoad", "RW_KB", "FullName"],
    )
    print(f"{args.prefix}: {len(ops)} op types, {len(layers)} layers")


if __name__ == "__main__":
    main()
