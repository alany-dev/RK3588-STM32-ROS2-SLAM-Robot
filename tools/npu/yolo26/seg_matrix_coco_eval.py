#!/usr/bin/env python3
"""COCOeval for seg-matrix predictions; writes a JSON with segm/bbox AP.

Protocol matches the ticket-01 baseline (eval_coco.py): COCOeval default maxDets
[1,10,100], board predictions conf 0.001 / IoU 0.7 / max_det 300 / mask logits > 0.

Usage:
  python3 seg_matrix_coco_eval.py --gt instances_val2017_subset300.json --pred results.json --out metrics.json
"""
import argparse
import json

import numpy as np
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True)
    ap.add_argument("--pred", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--name", default="")
    args = ap.parse_args()
    coco = COCO(args.gt)
    with open(args.pred, encoding="utf-8") as fh:
        dets = json.load(fh)
    good = [d for d in dets
            if all(np.isfinite(d["bbox"])) and np.isfinite(d["score"])]
    metrics = {
        "name": args.name or args.pred,
        "gt": args.gt,
        "pred": args.pred,
        "detections": len(dets),
        "valid_detections": len(good),
        "images": len(set(d["image_id"] for d in good)),
    }
    dt = coco.loadRes(good)
    for iou_type, prefix in (("segm", "mask"), ("bbox", "bbox")):
        ev = COCOeval(coco, dt, iou_type)
        ev.evaluate()
        ev.accumulate()
        ev.summarize()
        metrics[prefix + "_AP50"] = round(float(ev.stats[1]) * 100, 2)
        metrics[prefix + "_AP"] = round(float(ev.stats[0]) * 100, 2)
        metrics[prefix + "_AP75"] = round(float(ev.stats[2]) * 100, 2)
        print(f"{args.name} {iou_type}: AP50={metrics[prefix + '_AP50']:.2f} "
              f"AP={metrics[prefix + '_AP']:.2f} AP75={metrics[prefix + '_AP75']:.2f}")
    if args.out:
        with open(args.out, "w", encoding="utf-8") as fh:
            json.dump(metrics, fh, ensure_ascii=False, indent=2)
        print("wrote", args.out)


if __name__ == "__main__":
    main()
