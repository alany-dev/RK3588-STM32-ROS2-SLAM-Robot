#!/usr/bin/env python3
"""Dump the tensors of an ONNX graph in the form RKNN cfg / hybrid quantization uses.

The cfg produced by `hybrid_quantization_step1` names tensors by their post-fusion
ONNX output names (e.g. `/model.10/m/m.0/conv/Conv_output_0`), so mapping a tensor
back to its operator - and to the layer position that decides its cost - needs the
same fused graph the toolkit sees.

Subcommands:
  ops   --model X.onnx --out ops.json     list every node: index/op/name/inputs/outputs
  macs  --model X.onnx --out macs.json    per-node MAC estimate (Conv/ConvTranspose/MatMul/Gemm)

The MAC estimate mirrors what matters for NPU cost: H_out*W_out*C_out*(Cin/g)*k*k,
so grouped and depthwise convolutions count proportionally.
"""
import argparse
import json
from pathlib import Path

import onnx
from onnx import numpy_helper


def load_graph(path, infer=True):
    model = onnx.load(str(path), load_external_data=False)
    # value_info only covers the checkpoints the toolkit itself exported; Conv/MatMul
    # outputs are absent from it, so run shape inference once to fill the rest in.
    model = onnx.shape_inference.infer_shapes(model) if infer else model
    shapes, dtypes = {}, {}
    for vi in list(model.graph.input) + list(model.graph.output) + list(model.graph.value_info):
        dims = [d.dim_value if d.dim_value > 0 else -1 for d in vi.type.tensor_type.shape.dim]
        shapes[vi.name] = dims
        dtypes[vi.name] = vi.type.tensor_type.elem_type
    for init in model.graph.initializer:
        shapes[init.name] = list(init.dims)
        dtypes[init.name] = init.data_type
    inits = {i.name: numpy_helper.to_array(i) for i in model.graph.initializer}
    return model.graph, shapes, inits


def node_macs(node, shapes, inits):
    def hw(name):
        s = shapes.get(name)
        return s[2] * s[3] if s and len(s) == 4 and s[2] > 0 and s[3] > 0 else 0

    op = node.op_type
    if op == "Conv":
        w = inits.get(node.input[1])
        out = shapes.get(node.output[0])
        if w is None or not out or len(out) != 4 or out[2] <= 0:
            return 0
        cout, cin_g, kh, kw = w.shape
        g = 1
        for a in node.attribute:
            if a.name == "group":
                g = a.i
        return int(out[2] * out[3] * cout * cin_g * kh * kw)
    if op == "ConvTranspose":
        w = inits.get(node.input[1])
        x = shapes.get(node.input[0])
        out = shapes.get(node.output[0])
        if w is None or not out or len(out) != 4 or not x or len(x) != 4:
            return 0
        cin, cout_g, kh, kw = w.shape
        g = 1
        stride = 1
        for a in node.attribute:
            if a.name == "group":
                g = a.i
            elif a.name == "strides":
                stride = a.ints[0]
        return int(x[2] * x[3] * stride * stride * (cin // g) * cout_g * kh * kw)
    if op == "MatMul":
        a = shapes.get(node.input[0])
        b = shapes.get(node.input[1])
        if a and b and len(a) >= 2 and len(b) >= 2:
            return int(a[-2] * a[-1] * b[-1])
        return 0
    if op == "Gemm":
        a = shapes.get(node.input[0])
        b = shapes.get(node.input[1])
        if a and b and len(a) == 2 and len(b) == 2:
            return int(a[0] * a[1] * b[1])
        return 0
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["ops", "macs"])
    ap.add_argument("--model", required=True)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    graph, shapes, inits = load_graph(args.model)
    rows = []
    for i, node in enumerate(graph.node):
        row = {
            "i": i,
            "op": node.op_type,
            "name": node.name,
            "inputs": [x for x in node.input if x],
            "outputs": [x for x in node.output if x],
        }
        if args.cmd == "macs":
            row["macs"] = node_macs(node, shapes, inits)
            row["out_shape"] = shapes.get(node.output[0]) if node.output else None
            row["in_shape"] = shapes.get(node.input[0]) if node.input else None
        rows.append(row)

    payload = {"model": str(Path(args.model).resolve()), "n_nodes": len(rows), "nodes": rows}
    if args.cmd == "macs":
        payload["total_macs"] = sum(r["macs"] for r in rows)
        payload["by_op"] = {}
        for r in rows:
            payload["by_op"][r["op"]] = payload["by_op"].get(r["op"], 0) + r["macs"]
    text = json.dumps(payload)
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
        print(f"{args.cmd}: {len(rows)} nodes"
              + (f", total {payload['total_macs'] / 1e9:.2f} GMAC" if args.cmd == "macs" else "")
              + f" -> {args.out}")
    else:
        print(text)


if __name__ == "__main__":
    main()
