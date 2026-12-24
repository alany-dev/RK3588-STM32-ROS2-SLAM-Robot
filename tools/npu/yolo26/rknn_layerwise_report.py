#!/usr/bin/env python3
"""Summarize an `rknn.accuracy_analysis` dump into per-layer / per-stage error tables.

`rknn.accuracy_analysis(inputs=..., output_dir=DIR)` (rknn-toolkit2 2.3.2) writes
`DIR/error_analysis.txt` plus `DIR/{golden,simulator}/npy/*.npy` and
`DIR/map_name_to_file.txt`. The text file carries, per layer:

    layer_name    simulator_error
                  entire          single
                  cos    euc      cos    euc

`entire` accumulates error along the graph; `single` is the layer's own output error
against its golden input. This script parses that table, attaches the ONNX stage
(`/model.<n>/...`, matching the yolo26 backbone/neck order), and -- when the golden
npys are present -- turns `single_euc` into a relative L2 / SQNR using the golden
tensor norm, which is what makes layers of different fan-out comparable.

Usage:
    python3 rknn_layerwise_report.py --dir /tmp/rknn-quant/acc_sim --out-dir artifacts/layerwise
"""

import argparse
import json
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

LINE = re.compile(r"^\[(\w+)\]\s+(\S+)\s+([\d.]+)\s*\|\s*([\d.eE+-]+)\s+([\d.]+)\s*\|\s*([\d.eE+-]+)")
STAGE = re.compile(r"/model\.(\d+)/")


def parse_error_analysis(path):
    rows = []
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE.match(line)
        if not m:
            continue
        name = m.group(2)
        sm = STAGE.search(name)
        rows.append({
            "op": m.group(1),
            "name": name,
            "stage": int(sm.group(1)) if sm else None,
            "entire_cos": float(m.group(3)),
            "entire_euc": float(m.group(4)),
            "single_cos": float(m.group(5)),
            "single_euc": float(m.group(6)),
        })
    return rows


def load_file_map(path):
    mapping = {}
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0].startswith("/"):
            mapping[parts[0]] = parts[1].replace(".txt", ".npy")
    return mapping


def add_relative_error(rows, golden_dir, file_map):
    """rel_l2 = single_euc / ||golden||, sqnr_db = -20 log10(rel_l2)."""
    for r in rows:
        f = file_map.get(r["name"])
        if not f:
            continue
        p = Path(golden_dir) / f
        if not p.is_file():
            continue
        g = np.load(p).astype(np.float64)
        norm = float(np.linalg.norm(g))
        r["golden_norm"] = norm
        if norm <= 0:
            continue
        rel = r["single_euc"] / norm
        r["rel_l2"] = rel
        r["sqnr_db"] = float(-20.0 * np.log10(max(rel, 1e-12)))


def aggregate(rows, key, value="single_cos"):
    grouped = defaultdict(list)
    for r in rows:
        if r.get(key) is not None:
            grouped[r[key]].append(r)
    out = []
    for k in sorted(grouped):
        rs = grouped[k]
        vals = [r[value] for r in rs]
        out.append({key: k, "n": len(rs), "min": min(vals), "mean": float(np.mean(vals))})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", required=True, help="accuracy_analysis output directory")
    ap.add_argument("--out-dir", default="", help="where to write the JSON/CSV summaries")
    ap.add_argument("--top", type=int, default=15)
    args = ap.parse_args()

    d = Path(args.dir).expanduser()
    rows = parse_error_analysis(d / "error_analysis.txt")
    if not rows:
        raise SystemExit(f"no [op] rows in {d / 'error_analysis.txt'}")
    golden = d / "golden" / "npy"
    fmap = load_file_map(d / "map_name_to_file.txt") if (d / "map_name_to_file.txt").is_file() else {}
    if golden.is_dir() and fmap:
        add_relative_error(rows, golden, fmap)

    worst_single = sorted([r for r in rows if r.get("single_cos") is not None],
                          key=lambda r: r["single_cos"])[:args.top]
    with_rel = [r for r in rows if "rel_l2" in r]
    worst_rel = sorted(with_rel, key=lambda r: -r["rel_l2"])[:args.top]

    payload = {
        "dir": str(d),
        "layers": len(rows),
        "by_stage": aggregate(rows, "stage"),
        "by_op": aggregate(rows, "op"),
        "worst_single": worst_single,
        "worst_relative": worst_rel,
        "layers_detail": rows,
    }
    text = json.dumps(payload, ensure_ascii=False, indent=2)
    print(f"layers={len(rows)} with_relative={len(with_rel)}")
    print("worst single-layer cosine:")
    for r in worst_single:
        rel = f" rel={r['rel_l2'] * 100:6.2f}% sqnr={r['sqnr_db']:5.1f}dB" if "rel_l2" in r else ""
        print(f"  {r['op']:14s} {r['name']:55s} single={r['single_cos']:.5f} "
              f"entire={r['entire_cos']:.5f}{rel}")
    if args.out_dir:
        out = Path(args.out_dir).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        (out / "error_summary.json").write_text(text + "\n", encoding="utf-8")
        print(f"wrote {out / 'error_summary.json'}")


if __name__ == "__main__":
    main()
