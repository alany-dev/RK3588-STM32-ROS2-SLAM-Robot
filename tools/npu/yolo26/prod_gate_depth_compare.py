#!/usr/bin/env python3
"""Combine full-654 production and same-NV12 reference depth metrics."""
import argparse
import json
import numpy as np

MODES = ["raw", "median", "logls"]
KEYS = ["d1", "d2", "d3", "abs_rel", "sq_rel", "rmse", "rmse_log"]


def load_jsonl(path):
    rows = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                row = json.loads(line)
                rows[row["name"]] = row
    return rows


def aggregate(rows, mode):
    items = [r[mode] for r in rows if r.get(mode)]
    if not items:
        return None
    return {k: float(np.mean([it[k] for it in items])) for k in KEYS}


def delta_stats(values):
    a = np.asarray(values, dtype=np.float64)
    return {"mean": float(a.mean()), "std": float(a.std()), "min": float(a.min()),
            "max": float(a.max()), "mean_abs": float(np.mean(np.abs(a)))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prod-per-image", required=True)
    ap.add_argument("--ref-per-image", required=True)
    ap.add_argument("--prod-metrics", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    prod = load_jsonl(args.prod_per_image)
    ref = load_jsonl(args.ref_per_image)
    names = sorted(set(prod) & set(ref))
    prod_rows = [prod[n] for n in names]
    ref_rows = [ref[n] for n in names]
    with open(args.prod_metrics, encoding="utf-8") as fh:
        prod_metrics = json.load(fh)
    result = {
        "images": len(names),
        "production": {m: aggregate(prod_rows, m) for m in MODES},
        "reference_same_nv12": {m: aggregate(ref_rows, m) for m in MODES},
        "production_minus_reference_same_nv12": {},
        "raw_output_diff": {},
    }
    for mode in MODES:
        per_key = {}
        for k in KEYS:
            vals = [prod[n][mode][k] - ref[n][mode][k] for n in names
                    if prod[n].get(mode) and ref[n].get(mode)]
            if vals:
                per_key[k] = delta_stats(vals)
        result["production_minus_reference_same_nv12"][mode] = per_key
    d_raw = []
    for n in names:
        if "prod_diff" in ref[n]:
            d_raw.append(ref[n]["prod_diff"])
    if d_raw:
        result["raw_output_diff"] = {
            "frames": len(d_raw),
            "max_abs_max": max(d["max_abs"] for d in d_raw),
            "mean_abs_mean": float(np.mean([d["mean_abs"] for d in d_raw])),
            "rmse_mean": float(np.mean([d["rmse"] for d in d_raw])),
            "rel_l2_mean": float(np.mean([d["rel_l2"] for d in d_raw])),
            "corr_min": min(d["corr"] for d in d_raw),
            "corr_mean": float(np.mean([d["corr"] for d in d_raw])),
        }
    # d1 delta exceedance counts (paired per image)
    for mode in MODES:
        vals = [abs(prod[n][mode]["d1"] - ref[n][mode]["d1"]) for n in names
                if prod[n].get(mode) and ref[n].get(mode)]
        result.setdefault("d1_abs_delta_counts", {})[mode] = {
            "gt_0.005": int(sum(v > 0.005 for v in vals)),
            "gt_0.01": int(sum(v > 0.01 for v in vals)),
            "gt_0.05": int(sum(v > 0.05 for v in vals)),
        }
    result["production_original_image_reference"] = prod_metrics.get("reference_comparison")
    result["reference_original_image"] = "depth_matrix_eval_16x9.py eval16x9_n_640x480_int8_c32_nyu.json (654 images, original image path)"
    result["timing_ms"] = prod_metrics.get("timing_ms")
    med = result["production"]["median"]
    result["gate"] = {
        "metric_mode": "median",
        "d1_min": 0.78,
        "abs_rel_max": 0.16,
        "production_d1": med["d1"],
        "production_abs_rel": med["abs_rel"],
        "d1_pass": bool(med["d1"] >= 0.78),
        "abs_rel_pass": bool(med["abs_rel"] <= 0.16),
    }
    result["gate"]["pass"] = result["gate"]["d1_pass"] and result["gate"]["abs_rel_pass"]
    result["raw_output_stats"] = prod_metrics.get("raw_output_stats")
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    print(json.dumps({k: result[k] for k in ["images", "production", "reference_same_nv12",
                                              "production_minus_reference_same_nv12",
                                              "raw_output_diff", "d1_abs_delta_counts", "gate"]}, indent=2))


if __name__ == "__main__":
    main()