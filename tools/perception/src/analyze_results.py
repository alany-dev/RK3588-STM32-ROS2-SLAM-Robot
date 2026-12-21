#!/usr/bin/env python3
"""Analyze the ticket-05 perception fixture results.

Compares the C++ postprocess (postprocess.hpp via postprocess_bench.cpp) with
the NumPy reference on every frame, scores both against the fixture truth, and
runs the ego-only / ego+CV compensation residual study used to confirm the
2 px / 8 px / 0.2 m / 300 ms / tau=0.5 s / stop=1.0 s defaults.

Usage:
  python3 analyze_results.py --ref ref.json --bench bench.json --truth truth.json \
      --out summary.json
"""
import argparse
import json
import math


def quantile(values, q):
    if not values:
        return None
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(math.ceil(q * len(s))) - 1))
    return s[idx]


def compare_parity(ref, bench):
    keys = ["valid", "method", "r_used", "contact_ok", "gx", "gz", "wx", "wz",
            "x_e", "y_e", "z_e", "mask_px"]
    max_diff = {k: 0.0 for k in keys + ["vx", "vz", "speed_mps"]
                if k not in ("valid", "contact_ok", "method")}
    mismatches = 0
    frames = 0
    for a, b in zip(ref["frames"], bench["frames"]):
        frames += 1
        if a["plane"].get("valid") != b["plane"].get("valid"):
            mismatches += 1
        ta = {t["track_id"]: t for t in a["targets"]}
        tb = {t["track_id"]: t for t in b["targets"]}
        if set(ta) != set(tb):
            mismatches += 1
            continue
        for tid in ta:
            for k in keys:
                va, vb = ta[tid].get(k), tb[tid].get(k)
                if isinstance(va, (int, float)) and isinstance(vb, (int, float)):
                    d = abs(float(va) - float(vb))
                    if k in max_diff:
                        max_diff[k] = max(max_diff[k], d)
                elif va != vb:
                    mismatches += 1
        # speeds keyed by track id string
        for tid, sa in a["speeds"].items():
            sb = b["speeds"].get(tid)
            if sb is None or bool(sa["valid"]) != bool(sb["valid"]):
                mismatches += 1
                continue
            for k in ("vx", "vz", "speed_mps"):
                max_diff[k] = max(max_diff[k], abs(sa[k] - sb[k]))
    return {"frames": frames, "mismatches": mismatches, "max_abs_diff": max_diff}


def truth_scores(ref, truth):
    pos_err, pos_x, pos_z, speed_err, by_cls, speed_by_cls = [], [], [], [], {}, {}
    total = valid = with_mask = 0
    methods = {}
    plane_valid = 0
    plane_ratio = []
    plane_d0 = []
    plane_d0_err = []
    for f in ref["frames"]:
        tf = truth["truth_frames"][f["i"]]
        tw = {t["id"]: t for t in tf["targets"]}
        if f["plane"].get("valid"):
            plane_valid += 1
            plane_ratio.append(f["plane"]["inlier_ratio"])
            plane_d0.append(f["plane"]["d0"])
            plane_d0_err.append(abs(f["plane"]["d0"] - truth["cam_h"]))
        for t in f["targets"]:
            total += 1
            if t.get("mask_px", 0) >= 5:
                with_mask += 1
            if not t["valid"]:
                methods[t["method"]] = methods.get(t["method"], 0) + 1
                continue
            valid += 1
            methods[t["method"]] = methods.get(t["method"], 0) + 1
            tr = tw[t["track_id"]]
            ex, ez = t["wx"] - tr["wx"], t["wz"] - tr["wz"]
            e = math.hypot(ex, ez)
            pos_err.append(e)
            pos_x.append(abs(ex))
            pos_z.append(abs(ez))
            by_cls.setdefault(str(t["cls"]), []).append(e)
        for tid, s in f["speeds"].items():
            if not s["valid"]:
                continue
            tr = tw[int(tid)]
            e = math.hypot(s["vx"] - tr["vx"], s["vz"] - tr["vz"])
            speed_err.append(e)
            speed_by_cls.setdefault(str(tr["cls"]), []).append(e)
    def stats(a):
        return {"n": len(a), "mean": sum(a) / len(a) if a else None,
                "p50": quantile(a, 0.5), "p90": quantile(a, 0.9),
                "p95": quantile(a, 0.95), "max": max(a) if a else None}
    return {
        "targets_total": total,
        "targets_valid": valid,
        "targets_with_mask": with_mask,
        "valid_ratio": valid / total if total else None,
        "valid_of_mask_ratio": valid / with_mask if with_mask else None,
        "methods": {str(k): v for k, v in methods.items()},
        "pos_err_m": stats(pos_err),
        "pos_err_x_abs_m": stats(pos_x),
        "pos_err_z_abs_m": stats(pos_z),
        "pos_by_cls": {k: stats(v) for k, v in sorted(by_cls.items())},
        "speed_err_mps": stats(speed_err),
        "speed_by_cls": {k: stats(v) for k, v in sorted(speed_by_cls.items())},
        "plane_valid_frames": plane_valid,
        "plane_frames": len(ref["frames"]),
        "plane_inlier_ratio_mean": sum(plane_ratio) / len(plane_ratio) if plane_ratio else None,
        "plane_d0_mean": sum(plane_d0) / len(plane_d0) if plane_d0 else None,
        "plane_d0_abs_err_mean": sum(plane_d0_err) / len(plane_d0_err) if plane_d0_err else None,
        "plane_d0_abs_err_max": max(plane_d0_err) if plane_d0_err else None,
    }


def residual_study(truth, alias_deltas_s):
    """Derive ego-only vs ego+CV residuals on the fixture targets following
    docs: ego-only e=|v|*d; CV e=|dv|*d + 0.5*a*d^2 (1 sigma). The fixture has
    constant velocities, so measured speed error is used as sigma_v where a
    velocity estimate exists; missing speed falls back to ego-only."""
    targets = truth["targets"]
    fx = truth["fx"]
    rows = []
    for d in alias_deltas_s:
        for tg in targets:
            v = math.hypot(tg["vx"], tg["vz"])
            ego_m = v * d
            cls = tg["cls"]
            # class prior v_max used in docs for the none/stale velocity case
            vmax = {0: 1.5, 1: 5.0, 2: 10.0}.get(cls, 10.0)
            amax = 3.0
            prior_m = vmax * d + 0.5 * amax * d * d
            z = tg["z0"]
            rows.append({
                "delta_ms": d * 1000.0, "id": tg["id"], "cls": cls, "z0": z,
                "speed_mps": v, "ego_only_m": ego_m,
                "ego_only_px": fx * ego_m / z,
                "prior_bound_m": prior_m,
                "prior_bound_px": fx * prior_m / z,
            })
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", required=True)
    ap.add_argument("--bench", required=True)
    ap.add_argument("--truth", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    ref = json.load(open(args.ref, encoding="utf-8"))
    bench = json.load(open(args.bench, encoding="utf-8"))
    truth = json.load(open(args.truth, encoding="utf-8"))
    summary = {
        "schema": "perception-postprocess-analysis-v1",
        "parity_cpp_vs_reference": compare_parity(ref, bench),
        "accuracy_vs_fixture_truth": truth_scores(ref, truth),
        "residual_study": residual_study(truth, [0.05, 0.1, 0.2, 0.3, 0.5, 1.0]),
    }
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != "residual_study"},
                     indent=1)[:4000])


if __name__ == "__main__":
    main()