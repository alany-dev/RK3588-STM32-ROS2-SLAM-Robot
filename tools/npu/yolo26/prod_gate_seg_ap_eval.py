#!/usr/bin/env python3
"""Decode production seg path outputs on the 300-image COCO subset into
COCO detections JSON (RLE masks in the original image coordinate frame).

The production model input is a 1536x864 stretched frame letterboxed by RGA
into the 640x640 canvas (inner 640x360, pad_top=140).  The composition of
stretch (original -> 1536x864) and RGA letterbox (1536x864 -> 640x360) maps
the original image to the same 640x360 inner rectangle, so postprocess can
invert directly to the original image size with lb=(640,360,0,140)."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_seg_board import postprocess


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--meta', required=True)
    ap.add_argument('--prod-dir', default='')
    ap.add_argument('--ref-dir', default='')
    ap.add_argument('--out', required=True)
    ap.add_argument('--conf', type=float, default=0.001)
    ap.add_argument('--iou', type=float, default=0.7)
    ap.add_argument('--max-det', type=int, default=300)
    ap.add_argument('--lb', default='640,360,0,140',
                    help='letterbox new_w,new_h,pad_l,pad_top of the model input')
    args = ap.parse_args()
    lb = tuple(int(x) for x in args.lb.split(','))
    with open(args.meta, encoding='utf-8') as fh:
        meta = json.load(fh)
    rows = [r for r in meta['rows'] if r.get('source', '').endswith('.jpg')]
    results = []
    for idx, row in enumerate(rows):
        name = row['name']
        h, w = int(row['src_hw'][0]), int(row['src_hw'][1])
        if args.ref_dir:
            det = np.load(os.path.join(args.ref_dir, name + '_det.npy')).astype(np.float32)
            proto = np.load(os.path.join(args.ref_dir, name + '_proto.npy')).astype(np.float32)
        else:
            det = np.fromfile(os.path.join(args.prod_dir, name + '_out0.bin'),
                              dtype=np.uint16).view(np.float16).astype(np.float32).reshape(116, 8400)
            proto_hwc = np.fromfile(os.path.join(args.prod_dir, name + '_out1.bin'),
                                    dtype=np.uint16).view(np.float16).astype(np.float32).reshape(160, 160, 32)
            proto = np.ascontiguousarray(proto_hwc.transpose(2, 0, 1))
        outs = [np.ascontiguousarray(det, dtype=np.float32).reshape(-1),
                np.ascontiguousarray(proto, dtype=np.float32).reshape(-1)]
        dets = postprocess(outs, (h, w), lb,
                           conf_thres=args.conf, iou_thres=args.iou,
                           max_det=args.max_det)
        image_id = int(name.rsplit('_', 1)[-1])
        for d in dets:
            d['image_id'] = image_id
        results.extend(dets)
        if (idx + 1) % 25 == 0:
            print(f'{idx + 1}/{len(rows)} dets={len(results)}', flush=True)
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(results, fh, separators=(',', ':'))
    print(f'wrote {len(results)} detections for {len(rows)} images -> {args.out}')


if __name__ == '__main__':
    main()