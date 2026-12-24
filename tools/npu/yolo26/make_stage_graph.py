#!/usr/bin/env python3
"""Draw a stage-level (model.N) graph with RKNN CPU/NPU time.

Usage:
  /home/yang/rknn232-venv/bin/python tools/npu/yolo26/make_stage_graph.py \
      --onnx /home/yang/rknn232/weights/yolo26m-depth.onnx \
      --layers tools/npu/yolo26/results/raw/layer_profiles/mdepth_int8_layers.csv \
      --out tools/npu/yolo26/results/raw/layer_profiles/mdepth_int8_stage_graph

The full per-operator graph is in make_op_graph.py; this one collapses each
/model.N stage to one node so the dataflow and the CPU-heavy stages (e.g. the
depth head with linear Resize) are readable at a glance.
"""
from __future__ import annotations

import argparse
import csv
import html
import re
import subprocess
from collections import defaultdict
from pathlib import Path

import onnx


def stage_of(name: str) -> str:
    m = re.match(r"/model\.(\d+)/", name or "")
    return m.group(1) if m else "other"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", required=True, type=Path)
    ap.add_argument("--layers", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()

    model = onnx.load(str(args.onnx))
    stats = defaultdict(lambda: {"n": 0, "cpu": 0, "npu": 0, "resize_cpu": 0, "ops": defaultdict(int)})
    for row in csv.DictReader(args.layers.open()):
        full = row["FullName"]
        node = full.split(":", 1)[1] if ":" in full else full
        st = stage_of(node)
        s = stats[st]
        t = int(row["Time_us"])
        s["n"] += 1
        s["cpu" if row["Target"] == "CPU" else "npu"] += t
        if row["OpType"] == "Resize" and row["Target"] == "CPU":
            s["resize_cpu"] += t
        s["ops"][row["OpType"]] += t

    # stage edges from ONNX
    producer = {}
    for n in model.graph.node:
        for out in n.output:
            producer[out] = n
    edges = set()
    for n in model.graph.node:
        dst = stage_of(n.name)
        for inp in n.input:
            if inp in producer:
                src = stage_of(producer[inp].name)
                if src != dst:
                    edges.add((src, dst))

    stages = sorted(stats.keys(), key=lambda x: (x == "other", int(x) if x.isdigit() else 999))
    lines = [
        "digraph G {",
        "  rankdir=TB; nodesep=0.35; ranksep=0.35; fontsize=10;",
        '  node [shape=box, style=filled, fontsize=9];',
    ]
    for st in stages:
        s = stats[st]
        label = f"model.{st}\\nCPU {s['cpu']/1000:.1f}ms / NPU {s['npu']/1000:.1f}ms"
        if s["resize_cpu"]:
            label += f"\\nResize CPU {s['resize_cpu']/1000:.1f}ms"
        label += f"\\n{s['n']} layers"
        if s["cpu"] >= 5000:
            fill = "#f4a6a6"
        elif s["cpu"] > 0:
            fill = "#fbd5d5"
        else:
            fill = "#a9c9ff"
        label_html = html.escape(label).replace("\\n", "<br/>")
        lines.append(f'  stage_{st} [label=<{label_html}>, fillcolor="{fill}"];')
    for src, dst in sorted(edges):
        lines.append(f"  stage_{src} -> stage_{dst};")
    # explicit graph outputs so a collapsed head still shows its branches
    for out in model.graph.output:
        prod = producer.get(out.name)
        if prod is None:
            continue
        src = stage_of(prod.name)
        dims = [d.dim_value or d.dim_param for d in out.type.tensor_type.shape.dim]
        label = f"{out.name}\\n{dims}"
        label_html = html.escape(label).replace("\\n", "<br/>")
        lines.append(f'  out_{out.name} [label=<{label_html}>, shape=ellipse, fillcolor="#c7f0c2"];')
        lines.append(f"  stage_{src} -> out_{out.name};")
    lines.append("}")
    dot = "\n".join(lines) + "\n"
    args.out.with_suffix(".dot").write_text(dot)
    subprocess.run(["dot", "-Tsvg", str(args.out.with_suffix(".dot")), "-o", str(args.out.with_suffix(".svg"))], check=True)
    subprocess.run(["dot", "-Tpng", str(args.out.with_suffix(".dot")), "-o", str(args.out.with_suffix(".png"))], check=True)
    print(f"wrote {args.out.with_suffix('.dot')}, .svg, .png")


if __name__ == "__main__":
    main()
