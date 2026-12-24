#!/usr/bin/env python3
"""Draw an ONNX operator graph with RKNN NPU/CPU placement and layer time.

Usage:
  /home/yang/rknn232-venv/bin/python tools/npu/yolo26/make_op_graph.py \
      --onnx /home/yang/rknn232/weights/yolo26m-depth.onnx \
      --layers tools/npu/yolo26/results/raw/layer_profiles/mdepth_int8_layers.csv \
      --out tools/npu/yolo26/results/raw/layer_profiles/mdepth_int8_op_graph

The RKNN layer CSV is produced by parse_rknn_profile.py from a RKNN_LOG_LEVEL=4
log. RKNN FullName is "OpType:/onnx/node/name"; the script matches that node name
to the ONNX graph node. Nodes not present in the RKNN profile (for example a
Swish that was fused into ConvExSwish) are grey and labelled "fused/unknown".
"""
from __future__ import annotations

import argparse
import csv
import html
import subprocess
from pathlib import Path

import onnx


def load_layers(path: Path):
    by_node = {}
    for row in csv.DictReader(path.open()):
        full = row.get("FullName", "")
        if ":" in full:
            node = full.split(":", 1)[1]
            by_node[node] = row
    return by_node


def label_for(node, row):
    name = node.name or node.output[0]
    short = name.split("/")[-1]
    if row:
        target = row["Target"]
        us = int(row["Time_us"])
        return f"{node.op_type}\\n{short}\\n{target} {us}us"
    return f"{node.op_type}\\n{short}\\nfused/unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", required=True, type=Path)
    ap.add_argument("--layers", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()

    model = onnx.load(str(args.onnx))
    by_node = load_layers(args.layers)
    nodes = list(model.graph.node)
    name_to_id = {n.name: f"n{i}" for i, n in enumerate(nodes)}
    # Also allow matching by first output name if node.name is empty.
    out_to_id = {n.output[0]: f"n{i}" for i, n in enumerate(nodes)}
    producer = {}
    for i, n in enumerate(nodes):
        for out in n.output:
            producer[out] = f"n{i}"

    lines = [
        "digraph G {",
        '  rankdir=TB; nodesep=0.12; ranksep=0.22; fontsize=9;',
        '  node [shape=box, style=filled, fontsize=8, margin="0.03,0.02"];',
        '  edge [color="#888888", arrowsize=0.5];',
    ]
    for i, n in enumerate(nodes):
        nid = f"n{i}"
        row = by_node.get(n.name)
        if row is None:
            for out in n.output:
                if out in by_node:
                    row = by_node[out]
                    break
        if row:
            target = row["Target"]
            fill = {"CPU": "#f4a6a6", "NPU": "#a9c9ff", "GPU": "#d8b4fe"}.get(target, "#dddddd")
        else:
            fill = "#eeeeee"
        label = html.escape(label_for(n, row), quote=True).replace("\\n", "<br/>")
        # Use HTML-like labels for line breaks.
        lines.append(f'  {nid} [label=<{label}>, fillcolor="{fill}"];')
    # graph inputs
    for inp in model.graph.input:
        if inp.name in producer:
            continue
        lines.append(f'  input_{abs(hash(inp.name)) % 10**9} [label="IN\\n{html.escape(inp.name)}", fillcolor="#c7f0c2", shape=ellipse];')
    # edges
    for i, n in enumerate(nodes):
        nid = f"n{i}"
        for inp in n.input:
            if inp in producer:
                lines.append(f"  {producer[inp]} -> {nid};")
            elif inp in {x.name for x in model.graph.input}:
                lines.append(f"  input_{abs(hash(inp)) % 10**9} -> {nid};")
    lines.append("}")
    dot = "\n".join(lines) + "\n"
    args.out.with_suffix(".dot").write_text(dot)
    subprocess.run(["dot", "-Tsvg", str(args.out.with_suffix(".dot")), "-o", str(args.out.with_suffix(".svg"))], check=True)
    print(f"wrote {args.out.with_suffix('.dot')} and {args.out.with_suffix('.svg')}")


if __name__ == "__main__":
    main()
