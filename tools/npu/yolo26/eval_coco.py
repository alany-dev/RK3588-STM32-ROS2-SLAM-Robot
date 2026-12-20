#!/usr/bin/env python3
"""COCOeval helper for segmentation results (mask/bbox AP50, AP, AP75).

Usage:
  python3 eval_coco.py --gt instances_val2017_subset300.json --pred results.json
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
    args = ap.parse_args()
    coco = COCO(args.gt)
    with open(args.pred, encoding="utf-8") as fh:
        dets = json.load(fh)
    good = [d for d in dets
            if all(np.isfinite(d["bbox"])) and np.isfinite(d["score"])]
    print(f"detections={len(dets)} valid={len(good)}")
    dt = coco.loadRes(good)
    for iou_type in ("segm", "bbox"):
        ev = COCOeval(coco, dt, iou_type)  # default maxDets [1, 10, 100]; predictions use max_det=300
        ev.evaluate()
        ev.accumulate()
        ev.summarize()
        print(f"{iou_type}: AP50={ev.stats[1] * 100:.2f} AP={ev.stats[0] * 100:.2f} "
              f"AP75={ev.stats[2] * 100:.2f}")


if __name__ == "__main__":
    main()
