#!/usr/bin/env python3
"""High-confidence seg box comparison (>=0.25 / >=0.5) on a fixture list.

Decodes both paths with eval_seg_board.postprocess at conf=min(thresholds)
(same class-aware NMS IoU 0.7, max_det 300, mask threshold 0), then compares
the subset above each threshold.  Intended for the 30-image high-confidence
check without the cost of full 0.001 decoding."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_seg_board import postprocess
from prod_gate_seg_eval import compare_dets, diff_stats, load_prod_tensor

FRAME_H = 864
FRAME_W = 1536
DET_SIZE = 116 * 8400
PROTO_SIZE = 32 * 160 * 160


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", required=True)
    ap.add_argument("--prod-dir", required=True)
    ap.add_argument("--ref-dir", required=True)
    ap.add_argument("--ref-meta", required=True)
    ap.add_argument("--thresholds", default="0.25,0.5")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    thresholds = [float(x) for x in args.thresholds.split(",") if x.strip()]
    min_thr = min(thresholds)
    rows = []
    with open(args.list, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(line.split("\t", 1))
    with open(args.ref_meta, encoding="utf-8") as fh:
        ref_meta = {r["name"]: r for r in json.load(fh)["rows"]}
    per_thr = {str(t): [] for t in thresholds}
    fixtures = []
    for name, nv_path in rows:
        det = np.fromfile(os.path.join(args.prod_dir, name + "_out0.bin"),
                          dtype=np.uint16).view(np.float16).astype(np.float32).reshape(116, 8400)
        proto_hwc = np.fromfile(os.path.join(args.prod_dir, name + "_out1.bin"),
                                dtype=np.uint16).view(np.float16).astype(np.float32).reshape(160, 160, 32)
        proto = np.ascontiguousarray(proto_hwc.transpose(2, 0, 1))
        det_ref = np.load(os.path.join(args.ref_dir, name + "_det.npy"))
        proto_ref = np.load(os.path.join(args.ref_dir, name + "_proto.npy"))
        lb = ref_meta[name]["lb"]
        def decode(d, p):
            outs = [np.ascontiguousarray(d, dtype=np.float32).reshape(-1),
                    np.ascontiguousarray(p, dtype=np.float32).reshape(-1)]
            return postprocess(outs, (FRAME_H, FRAME_W), tuple(lb),
                               conf_thres=min_thr, iou_thres=0.7, max_det=300)
        dets_prod = decode(det, proto)
        dets_ref = decode(det_ref, proto_ref)
        item = {"name": name, "thresholds": {}}
        for thr in thresholds:
            a = [d for d in dets_prod if d["score"] >= thr]
            b = [d for d in dets_ref if d["score"] >= thr]
            cmp = compare_dets(a, b, with_masks=True)
            item["thresholds"][str(thr)] = {k: cmp[k] for k in
                ("prod_count", "ref_count", "matched", "unmatched_prod", "unmatched_ref",
                 "box_max_abs_px", "box_mean_abs_px", "score_max_abs", "score_mean_abs",
                 "mask_iou_mean", "mask_iou_min", "mask_diff_frac_mean")}
            per_thr[str(thr)].append(cmp)
        fixtures.append(item)
        print(name, json.dumps(item["thresholds"]), flush=True)
    summary = {"fixtures": len(fixtures), "thresholds": {}}
    for thr in thresholds:
        cmps = per_thr[str(thr)]
        summary["thresholds"][str(thr)] = {
            "prod_count": int(sum(c["prod_count"] for c in cmps)),
            "ref_count": int(sum(c["ref_count"] for c in cmps)),
            "matched": int(sum(c["matched"] for c in cmps)),
            "unmatched_prod": int(sum(c["unmatched_prod"] for c in cmps)),
            "unmatched_ref": int(sum(c["unmatched_ref"] for c in cmps)),
            "box_max_abs_px": float(max(c["box_max_abs_px"] for c in cmps)),
            "box_mean_abs_px": float(np.mean([c["box_mean_abs_px"] for c in cmps])),
            "score_max_abs": float(max(c["score_max_abs"] for c in cmps)),
            "score_mean_abs": float(np.mean([c["score_mean_abs"] for c in cmps])),
            "mask_iou_mean": float(np.mean([c["mask_iou_mean"] for c in cmps
                                             if c["mask_iou_mean"] is not None])),
            "mask_iou_min": float(min(c["mask_iou_min"] for c in cmps
                                       if c["mask_iou_min"] is not None)),
            "mask_diff_frac_mean": float(np.mean([c["mask_diff_frac_mean"] for c in cmps
                                                   if c["mask_diff_frac_mean"] is not None])),
        }
    result = {"summary": summary, "per_fixture": fixtures}
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()