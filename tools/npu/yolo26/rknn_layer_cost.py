#!/usr/bin/env python3
"""Cost-ordered view of the tensors named in an RKNN quantization cfg.

The cfg written by `hybrid_quantization_step1` names every quantized tensor, but not
the operator that produced it or how much work it does. With the fused graph dumped by
`rknn_graph_io.py ops` this joins the two, so a hybrid-quantization whitelist can be
built from real layer names instead of guesses.

Inputs:
  --cfg        {name}.quantization.cfg (step1 output, before editing)
  --ops        rknn_graph_io.py ops output for the fused graph (check3_fuse_ops.onnx)
  --macs       rknn_graph_io.py macs output for the same fused graph

Output (default stdout JSON): every tensor with its operator, producer index, MACs,
output shape, and activation bytes, sorted by MACs descending, plus per-stage totals
at the /model.N level so stage 0 (P1) and stage 23 (output head) are separable.

Usage:
  python rknn_graph_io.py ops  --model hybrid/check3_fuse_ops.onnx --out ops.json
  python rknn_graph_io.py macs --model hybrid/check3_fuse_ops.onnx --out macs.json
  python rknn_layer_cost.py --cfg m.quantization.cfg --ops ops.json --macs macs.json \
      --out costs.json
"""
import argparse
import json
import re
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cfg", required=True)
    ap.add_argument("--ops", required=True)
    ap.add_argument("--macs", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--top", type=int, default=25)
    args = ap.parse_args()

    names = re.findall(r"^    (/[^\s:]+):", Path(args.cfg).read_text(encoding="utf-8"), re.M)
    ops = json.loads(Path(args.ops).read_text(encoding="utf-8"))
    macs = {n["outputs"][0]: n for n in
            json.loads(Path(args.macs).read_text(encoding="utf-8"))["nodes"] if n["outputs"]}

    consumer = {}
    for node in ops["nodes"]:
        for tensor in node["inputs"]:
            seen = consumer.get(tensor)
            if seen is None or node["i"] < seen["i"]:
                consumer[tensor] = {"i": node["i"], "op": node["op"], "name": node["name"]}

    rows = []
    for name in names:
        m = macs.get(name, {})
        shape = m.get("out_shape")
        elems = 1
        for d in shape or []:
            elems *= max(d, 1)
        stage = re.match(r"^/model\.(\d+)/", name)
        rows.append({
            "tensor": name,
            "op": m.get("op"),
            "macs": m.get("macs", 0),
            "shape": shape,
            "act_bytes_fp16": elems * 2,
            "stage": int(stage.group(1)) if stage else -1,
            "producer": consumer.get(name),
        })
    rows.sort(key=lambda r: -r["macs"])

    by_stage = {}
    for r in rows:
        by_stage[str(r["stage"])] = by_stage.get(str(r["stage"]), 0) + r["macs"]
    total = sum(r["macs"] for r in rows)
    payload = {
        "cfg": str(Path(args.cfg).resolve()),
        "n_tensors": len(rows),
        "total_macs": total,
        "stage_macs": by_stage,
        "rows": rows,
    }
    text = json.dumps(payload, indent=1)
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
    print(f"tensors={len(rows)} total={total / 1e9:.2f} GMAC")
    print(f"{'MACs(G)':>8} {'stage':>5} {'op':<10} tensor")
    for r in rows[:args.top]:
        print(f"{r['macs'] / 1e9:8.3f} {r['stage']:5d} {str(r['op']):<10} {r['tensor']}")


if __name__ == "__main__":
    main()
