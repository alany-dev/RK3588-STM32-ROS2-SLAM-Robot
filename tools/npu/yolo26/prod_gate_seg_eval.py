#!/usr/bin/env python3
"""CPU compare of production seg RknnModelExecutor outputs vs standard API.

Reads raw FP16 outputs from a production-style dir + reference .npy outputs
from prod_gate_seg_ref on the SAME NV12 frames, checks the production output
contract (dims/order/dtype/bytes), compares raw tensors, decodes with the same
eval_seg_board.postprocess (conf 0.001, class-aware NMS 0.7, max_det 300, mask
threshold 0) and reports matched boxes / max box+score diff / mask IoU, plus
score-threshold stratified comparisons (high-confidence detections).
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_seg_board import postprocess

DET_SIZE = 116 * 8400
PROTO_SIZE = 32 * 160 * 160
FRAME_H = 864
FRAME_W = 1536
THRESHOLDS = [0.25, 0.1, 0.05, 0.01]


def prod_elements(dims):
    n = 1
    for d in dims:
        n *= int(d)
    return n


def load_prod_meta(path):
    rows = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                row = json.loads(line)
                rows[row["name"]] = row
    return rows


def load_prod_tensor(out_dir, meta, name, tensor):
    path = os.path.join(out_dir, f"{name}_out{tensor['index']}.bin")
    raw = np.fromfile(path, dtype=np.uint16)
    arr = raw.view(np.float16).astype(np.float32)
    dims = [int(d) for d in tensor["dims"]]
    arr = arr.reshape(dims)
    arr = np.squeeze(arr)
    return arr


def diff_stats(prod, ref):
    prod = np.asarray(prod, dtype=np.float32)
    ref = np.asarray(ref, dtype=np.float32)
    if prod.shape != ref.shape:
        raise ValueError(f"shape mismatch prod={prod.shape} ref={ref.shape}")
    finite = np.isfinite(prod) & np.isfinite(ref)
    p = prod[finite].astype(np.float64)
    r = ref[finite].astype(np.float64)
    if p.size == 0:
        return {"finite_pairs": 0, "prod_nonfinite": int(np.size(prod)),
                "ref_nonfinite": int(np.size(ref))}
    d = p - r
    denom = float(np.sqrt(np.sum(r * r)))
    corr = float(np.corrcoef(p, r)[0, 1]) if p.size > 1 and np.std(p) > 0 and np.std(r) > 0 else 1.0
    return {
        "finite_pairs": int(finite.sum()),
        "prod_nonfinite": int(np.size(prod) - np.count_nonzero(np.isfinite(prod))),
        "ref_nonfinite": int(np.size(ref) - np.count_nonzero(np.isfinite(ref))),
        "max_abs": float(np.max(np.abs(d))),
        "mean_abs": float(np.mean(np.abs(d))),
        "rmse": float(np.sqrt(np.mean(d * d))),
        "rel_l2": float(np.sqrt(np.sum(d * d)) / max(denom, 1e-12)),
        "corr": corr,
        "prod_min": float(np.min(prod[np.isfinite(prod)])) if np.isfinite(prod).any() else None,
        "prod_max": float(np.max(prod[np.isfinite(prod)])) if np.isfinite(prod).any() else None,
        "prod_mean": float(np.mean(prod[np.isfinite(prod)])) if np.isfinite(prod).any() else None,
        "prod_zero_frac": float(np.mean(prod == 0.0)),
        "ref_zero_frac": float(np.mean(ref == 0.0)),
    }


def box_xyxy(d):
    x, y, w, h = d["bbox"]
    return (float(x), float(y), float(x + w), float(y + h))


def box_iou(a, b):
    xx1 = max(a[0], b[0])
    yy1 = max(a[1], b[1])
    xx2 = min(a[2], b[2])
    yy2 = min(a[3], b[3])
    inter = max(0.0, xx2 - xx1) * max(0.0, yy2 - yy1)
    ai = max(0.0, (a[2] - a[0]) * (a[3] - a[1]))
    bi = max(0.0, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / (ai + bi - inter + 1e-12)


def rle_decode(counts, h, w):
    counts = np.asarray(counts, dtype=np.int64)
    total = int(h) * int(w)
    if counts.size == 0:
        return np.zeros((h, w), dtype=bool)
    vals = (np.arange(counts.size) % 2) == 1
    flat = np.repeat(vals, counts)
    if flat.size < total:
        flat = np.concatenate([flat, np.zeros(total - flat.size, dtype=bool)])
    return flat[:total].reshape((h, w), order="F")


def decode(det, proto, lb):
    outs = [np.ascontiguousarray(det, dtype=np.float32).reshape(-1),
            np.ascontiguousarray(proto, dtype=np.float32).reshape(-1)]
    return postprocess(outs, (FRAME_H, FRAME_W), tuple(lb),
                       conf_thres=0.001, iou_thres=0.7, max_det=300)


def compare_dets(a, b, with_masks=True):
    used = [False] * len(b)
    pairs = []
    unmatched_a = []
    order = sorted(range(len(a)), key=lambda i: -a[i]["score"])
    for i in order:
        A = box_xyxy(a[i])
        cls = int(a[i]["category_id"])
        best = -1
        best_iou = 0.0
        for j, d in enumerate(b):
            if used[j] or int(d["category_id"]) != cls:
                continue
            iou = box_iou(A, box_xyxy(d))
            if iou > best_iou:
                best_iou = iou
                best = j
        if best >= 0 and best_iou >= 0.5:
            used[best] = True
            pairs.append((i, best, best_iou))
        else:
            unmatched_a.append(i)
    unmatched_b = [j for j, u in enumerate(used) if not u]
    box_diffs = []
    score_diffs = []
    mask_ious = []
    mask_diff_fracs = []
    for i, j, _ in pairs:
        A = box_xyxy(a[i])
        B = box_xyxy(b[j])
        box_diffs.extend([abs(A[k] - B[k]) for k in range(4)])
        score_diffs.append(abs(float(a[i]["score"]) - float(b[j]["score"])))
        if with_masks:
            ma = rle_decode(a[i]["segmentation"]["counts"], FRAME_H, FRAME_W)
            mb = rle_decode(b[j]["segmentation"]["counts"], FRAME_H, FRAME_W)
            inter = int(np.logical_and(ma, mb).sum())
            union = int(np.logical_or(ma, mb).sum())
            mask_ious.append(float(inter / union) if union else 1.0)
            mask_diff_fracs.append(float(np.logical_xor(ma, mb).mean()))
    return {
        "prod_count": len(a),
        "ref_count": len(b),
        "matched": len(pairs),
        "unmatched_prod": len(unmatched_a),
        "unmatched_ref": len(unmatched_b),
        "box_max_abs_px": float(max(box_diffs)) if box_diffs else 0.0,
        "box_mean_abs_px": float(np.mean(box_diffs)) if box_diffs else 0.0,
        "score_max_abs": float(max(score_diffs)) if score_diffs else 0.0,
        "score_mean_abs": float(np.mean(score_diffs)) if score_diffs else 0.0,
        "mask_iou_mean": float(np.mean(mask_ious)) if mask_ious else None,
        "mask_iou_min": float(min(mask_ious)) if mask_ious else None,
        "mask_diff_frac_mean": float(np.mean(mask_diff_fracs)) if mask_diff_fracs else None,
        "unmatched_prod_top": [
            {"category_id": int(a[i]["category_id"]), "score": float(a[i]["score"]),
             "bbox": [float(v) for v in a[i]["bbox"]]}
            for i in sorted(unmatched_a, key=lambda k: -a[k]["score"])[:5]
        ],
        "unmatched_ref_top": [
            {"category_id": int(b[j]["category_id"]), "score": float(b[j]["score"]),
             "bbox": [float(v) for v in b[j]["bbox"]]}
            for j in sorted(unmatched_b, key=lambda k: -b[k]["score"])[:5]
        ],
    }


def top_dets(dets, n=10):
    out = []
    for d in sorted(dets, key=lambda x: -x["score"])[:n]:
        out.append({"category_id": int(d["category_id"]),
                    "score": float(d["score"]),
                    "bbox": [float(v) for v in d["bbox"]]})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--prod-meta", required=True)
    ap.add_argument("--ref-dir", required=True)
    ap.add_argument("--ref-meta", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--samples", default="")
    ap.add_argument("--label", default="")
    args = ap.parse_args()
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(line.split("\t", 1))
    with open(args.ref_meta, encoding="utf-8") as fh:
        ref_meta = {r["name"]: r for r in json.load(fh)["rows"]}
    prod_meta = load_prod_meta(args.prod_meta)
    fixtures = []
    prod_nonfinite = []
    ref_nonfinite = []
    threshold_agg = {str(t): {"prod_count": 0, "ref_count": 0, "matched": 0,
                              "box_max_abs_px": 0.0, "score_max_abs": 0.0} for t in THRESHOLDS}
    contract_ok_all = True
    for name, nv_path in rows:
        if name not in prod_meta or name not in ref_meta:
            print("missing meta for", name, file=sys.stderr)
            continue
        pm = prod_meta[name]
        tensors = pm["tensors"]
        det_ts = [t for t in tensors if prod_elements(t["dims"]) == DET_SIZE]
        proto_ts = [t for t in tensors if prod_elements(t["dims"]) == PROTO_SIZE]
        contract = {
            "tensor_count": len(tensors),
            "det_dims": det_ts[0]["dims"] if len(det_ts) == 1 else [t["dims"] for t in det_ts],
            "proto_dims": proto_ts[0]["dims"] if len(proto_ts) == 1 else [t["dims"] for t in proto_ts],
            "det_dtype": det_ts[0]["dtype"] if len(det_ts) == 1 else None,
            "proto_dtype": proto_ts[0]["dtype"] if len(proto_ts) == 1 else None,
            "det_bytes": det_ts[0]["bytes"] if len(det_ts) == 1 else None,
            "proto_bytes": proto_ts[0]["bytes"] if len(proto_ts) == 1 else None,
            "det_scale": det_ts[0]["scale"] if len(det_ts) == 1 else None,
            "det_zp": det_ts[0]["zp"] if len(det_ts) == 1 else None,
            "proto_scale": proto_ts[0]["scale"] if len(proto_ts) == 1 else None,
            "proto_zp": proto_ts[0]["zp"] if len(proto_ts) == 1 else None,
        }
        contract_ok = (
            len(tensors) == 2 and len(det_ts) == 1 and len(proto_ts) == 1
            and det_ts[0]["dims"] == [1, 116, 8400]
            and proto_ts[0]["dims"] == [1, 160, 160, 32]
            and det_ts[0]["dtype"] == "fp16" and proto_ts[0]["dtype"] == "fp16"
            and det_ts[0]["bytes"] == DET_SIZE * 2
            and proto_ts[0]["bytes"] == PROTO_SIZE * 2
            and float(det_ts[0]["scale"]) == 1.0 and int(det_ts[0]["zp"]) == 0
            and float(proto_ts[0]["scale"]) == 1.0 and int(proto_ts[0]["zp"]) == 0
        )
        contract["ok"] = bool(contract_ok)
        contract_ok_all = contract_ok_all and contract_ok
        if not contract_ok:
            print(f"contract mismatch for {name}: {contract}", file=sys.stderr)
        det_prod = load_prod_tensor(args.prod_dir, pm, name, det_ts[0]).reshape(116, 8400)
        proto_prod_hwc = load_prod_tensor(args.prod_dir, pm, name, proto_ts[0])
        if proto_prod_hwc.shape == (160, 160, 32):
            proto_prod = np.ascontiguousarray(proto_prod_hwc.transpose(2, 0, 1))
        elif proto_prod_hwc.shape == (32, 160, 160):
            proto_prod = proto_prod_hwc
        else:
            raise SystemExit(f"unexpected production proto shape {proto_prod_hwc.shape} for {name}")
        det_ref = np.load(os.path.join(args.ref_dir, name + "_det.npy"))
        proto_ref = np.load(os.path.join(args.ref_dir, name + "_proto.npy"))
        ds = diff_stats(det_prod, det_ref)
        ps = diff_stats(proto_prod, proto_ref)
        ds_groups = {
            "box": diff_stats(det_prod[0:4], det_ref[0:4]),
            "score": diff_stats(det_prod[4:84], det_ref[4:84]),
            "coeff": diff_stats(det_prod[84:116], det_ref[84:116]),
        }
        prod_nonfinite.append(ds["prod_nonfinite"])
        ref_nonfinite.append(ds["ref_nonfinite"])
        lb = ref_meta[name]["lb"]
        dets_prod = decode(det_prod, proto_prod, lb)
        dets_ref = decode(det_ref, proto_ref, lb)
        cmp = compare_dets(dets_prod, dets_ref)
        thr_stats = {}
        for thr in THRESHOLDS:
            a = [d for d in dets_prod if d["score"] >= thr]
            b = [d for d in dets_ref if d["score"] >= thr]
            tcmp = compare_dets(a, b, with_masks=False)
            thr_stats[str(thr)] = {k: tcmp[k] for k in
                                   ("prod_count", "ref_count", "matched",
                                    "box_max_abs_px", "score_max_abs")}
            agg = threshold_agg[str(thr)]
            agg["prod_count"] += tcmp["prod_count"]
            agg["ref_count"] += tcmp["ref_count"]
            agg["matched"] += tcmp["matched"]
            agg["box_max_abs_px"] = max(agg["box_max_abs_px"], tcmp["box_max_abs_px"])
            agg["score_max_abs"] = max(agg["score_max_abs"], tcmp["score_max_abs"])
        fixture = {
            "name": name,
            "nv12": nv_path,
            "contract": contract,
            "det_raw": ds,
            "det_raw_groups": ds_groups,
            "proto_raw": ps,
            "decode": cmp,
            "score_thresholds": thr_stats,
            "top_prod": top_dets(dets_prod),
            "top_ref": top_dets(dets_ref),
        }
        fixtures.append(fixture)
        print(f"{name}: prod={cmp['prod_count']} ref={cmp['ref_count']} matched={cmp['matched']} "
              f"box_max={cmp['box_max_abs_px']:.3f}px score_max={cmp['score_max_abs']:.5f} "
              f"mask_iou_mean={cmp['mask_iou_mean']} "
              f"score_rel_l2={ds_groups['score'].get('rel_l2')} proto_rel_l2={ps.get('rel_l2')}",
              flush=True)
    n = len(fixtures)
    def agg_group(key, field, mode="max"):
        vals = [f[key].get(field) for f in fixtures if f.get(key) and f[key].get(field) is not None]
        if not vals:
            return None
        return max(vals) if mode == "max" else float(np.mean(vals))
    summary = {
        "label": args.label,
        "prod_dir": args.prod_dir,
        "prod_meta": args.prod_meta,
        "inputs": [name for name, _ in rows],
        "fixtures": n,
        "contract_ok": bool(contract_ok_all),
        "prod_detections": int(sum(f["decode"]["prod_count"] for f in fixtures)),
        "ref_detections": int(sum(f["decode"]["ref_count"] for f in fixtures)),
        "matched_detections": int(sum(f["decode"]["matched"] for f in fixtures)),
        "unmatched_prod": int(sum(f["decode"]["unmatched_prod"] for f in fixtures)),
        "unmatched_ref": int(sum(f["decode"]["unmatched_ref"] for f in fixtures)),
        "box_max_abs_px": agg_group("decode", "box_max_abs_px"),
        "box_mean_abs_px_mean": agg_group("decode", "box_mean_abs_px", "mean"),
        "score_max_abs": agg_group("decode", "score_max_abs"),
        "mask_iou_mean": float(np.mean([f["decode"]["mask_iou_mean"] for f in fixtures
                                         if f["decode"]["mask_iou_mean"] is not None]))
                        if any(f["decode"]["mask_iou_mean"] is not None for f in fixtures) else None,
        "mask_iou_min": agg_group("decode", "mask_iou_min", "min"),
        "mask_diff_frac_mean": float(np.mean([f["decode"]["mask_diff_frac_mean"] for f in fixtures
                                               if f["decode"]["mask_diff_frac_mean"] is not None]))
                               if any(f["decode"]["mask_diff_frac_mean"] is not None for f in fixtures) else None,
        "det_raw_groups": {
            g: {
                "max_abs_max": float(max(f["det_raw_groups"][g]["max_abs"] for f in fixtures)),
                "mean_abs_mean": float(np.mean([f["det_raw_groups"][g]["mean_abs"] for f in fixtures])),
                "rel_l2_max": float(max(f["det_raw_groups"][g]["rel_l2"] for f in fixtures)),
                "corr_min": float(min(f["det_raw_groups"][g]["corr"] for f in fixtures)),
            }
            for g in ("box", "score", "coeff")
        },
        "prod_nonfinite_total": int(sum(prod_nonfinite)),
        "ref_nonfinite_total": int(sum(ref_nonfinite)),
        "raw_output_stats": {
            "prod_zero_frac_max": float(max(f["det_raw"]["prod_zero_frac"] for f in fixtures)),
            "ref_zero_frac_max": float(max(f["det_raw"]["ref_zero_frac"] for f in fixtures)),
        },
        "proto_raw": {
            "max_abs_max": agg_group("proto_raw", "max_abs"),
            "mean_abs_mean": agg_group("proto_raw", "mean_abs", "mean"),
            "rel_l2_max": agg_group("proto_raw", "rel_l2"),
            "corr_min": agg_group("proto_raw", "corr", "min"),
        },
        "score_thresholds": threshold_agg,
    }
    # Descriptive verdict (no arbitrary pass/fail on model sensitivity).
    det_groups = summary["det_raw_groups"]
    summary["verdict"] = {
        "contract_ok": bool(contract_ok_all),
        "nonfinite_values": {"prod_nonfinite_total": summary["prod_nonfinite_total"],
                             "ref_nonfinite_total": summary["ref_nonfinite_total"]},
        "class_scores_similar": bool(det_groups["score"]["mean_abs_mean"] < 1e-3
                                   and det_groups["score"]["max_abs_max"] < 1.0),
        "prototypes_similar": bool(summary["proto_raw"]["rel_l2_max"] < 0.10),
        "box_regression_sensitive": bool(det_groups["box"]["rel_l2_max"] > 0.10),
        "high_conf_0_25": summary["score_thresholds"]["0.25"],
        "note": "RGA vs cv2 input preprocessing difference; class scores and prototypes track closely, "
                "box coordinates are much more sensitive (includes model-emitted inf anchors filtered by decode)",
    }
    result = {"summary": summary, "per_fixture": fixtures}
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    if args.samples:
        with open(args.samples, "w", encoding="utf-8") as fh:
            json.dump(fixtures, fh, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()