#!/usr/bin/env python3
"""Same-GT bbox comparison of seg preprocessing choices on 16:9 frames.

Maps the current 16:9-letterbox predictions (decoded in the 16:9 frame, e.g.
640x360) into the crop43 GT frame (1152x864) and evaluates bbox AP with
COCOeval.  Only boxes are mapped (no masks), so this is cheap; it isolates
the effect of the preprocessing geometry on the same annotations as the
16:9->4:3 center-crop protocol."""
import argparse
import json
import os
import sys

from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pred', required=True, help='detections in 16:9 frame coords')
    ap.add_argument('--meta43', required=True, help='crop43 meta (crop16x9/crop43 xywh)')
    ap.add_argument('--gt', required=True, help='crop43 GT COCO json')
    ap.add_argument('--out', required=True)
    ap.add_argument('--threshold', type=float, default=0.0)
    args = ap.parse_args()
    with open(args.meta43, encoding='utf-8') as fh:
        m43 = json.load(fh)['rows']
    img_meta = {}
    for row in m43:
        iid = int(row['name'].rsplit('_', 1)[-1])
        img_meta[iid] = row
    with open(args.pred, encoding='utf-8') as fh:
        dets = json.load(fh)
    mapped = []
    dropped = 0
    for d in dets:
        row = img_meta.get(d['image_id'])
        if row is None:
            continue
        x16, y16, w16, h16 = row['crop16x9_xywh']
        fx, fy, fw, fh = row['crop43_xywh']
        # 16:9 frame (w16 x h16) -> crop43 GT frame (1152 x 864)
        sx = 1152.0 / fw
        sy = 864.0 / fh
        ox = fx - x16
        oy = fy - y16
        bx, by, bw, bh = d['bbox']
        x1 = (bx - ox) * sx
        y1 = (by - oy) * sy
        x2 = (bx + bw - ox) * sx
        y2 = (by + bh - oy) * sy
        x1 = max(0.0, min(1152.0, x1))
        x2 = max(0.0, min(1152.0, x2))
        y1 = max(0.0, min(864.0, y1))
        y2 = max(0.0, min(864.0, y2))
        if x2 - x1 < 1 or y2 - y1 < 1:
            dropped += 1
            continue
        if d.get('score', 1.0) < args.threshold:
            continue
        mapped.append({'image_id': d['image_id'], 'category_id': d['category_id'],
                       'bbox': [x1, y1, x2 - x1, y2 - y1], 'score': d['score']})
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(mapped, fh, separators=(',', ':'))
    coco = COCO(args.gt)
    dt = coco.loadRes(mapped)
    ev = COCOeval(coco, dt, 'bbox')
    ev.evaluate()
    ev.accumulate()
    ev.summarize()
    metrics = {'pred': args.pred, 'gt': args.gt, 'detections': len(mapped),
               'dropped_outside_crop': dropped,
               'bbox_AP50': round(float(ev.stats[1]) * 100, 2),
               'bbox_AP': round(float(ev.stats[0]) * 100, 2),
               'bbox_AP75': round(float(ev.stats[2]) * 100, 2)}
    with open(args.out + '.metrics.json', 'w', encoding='utf-8') as fh:
        json.dump(metrics, fh, indent=2)
    print(json.dumps(metrics))


if __name__ == '__main__':
    main()