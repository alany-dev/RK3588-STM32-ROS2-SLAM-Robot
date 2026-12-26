#!/usr/bin/env python3
"""PyTorch Ultralytics val on the COCO subset300 for one2many vs one2one head (seg-matrix, ticket 19).

Used for the head-mode timebox: checks whether the one2one branch in the YOLO26n-seg
checkpoint is trained and what AP it reaches under the standard Ultralytics val protocol.
"""
import argparse
import json

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--end2end", action="store_true")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    model = YOLO(args.weights)
    if args.end2end:
        model.model.model[-1].end2end = True
    metrics = model.val(data=args.data, imgsz=args.imgsz, conf=0.001, iou=0.7,
                        max_det=300, batch=1, device="cpu", workers=0,
                        plots=False, save_json=False, verbose=False)
    res = {
        "weights": args.weights,
        "data": args.data,
        "imgsz": args.imgsz,
        "head": "one2one(end2end=True)" if args.end2end else "one2many(default)",
        "mask_AP50": round(float(metrics.seg.map50) * 100, 2),
        "mask_AP": round(float(metrics.seg.map) * 100, 2),
        "mask_AP75": round(float(metrics.seg.map75) * 100, 2),
        "bbox_AP50": round(float(metrics.box.map50) * 100, 2),
        "bbox_AP": round(float(metrics.box.map) * 100, 2),
        "bbox_AP75": round(float(metrics.box.map75) * 100, 2),
    }
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(res, fh, ensure_ascii=False, indent=2)
    print(json.dumps(res, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
