#!/usr/bin/env python3
"""Build a 16:9 center-crop COCO subset GT + NV12 fixtures.

Simulates a 16:9 camera frame with the same horizontal FOV and object pixel
scale as the 4:3 COCO image (no distortion, unlike the stretch protocol).
Crops each image to the largest centered 16:9 rectangle, transforms GT
masks/boxes into the crop, and writes 1536x864 NV12 fixtures for the
production path (uniform upscale of the 16:9 crop)."""
import argparse
import json
import os
import sys

import cv2
import numpy as np
from pycocotools import mask as mask_utils
from pycocotools.coco import COCO

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from prod_gate_nv12 import rgb_to_nv12


def crop_16x9(h, w):
    if w * 9 >= h * 16:
        cw = int(round(h * 16 / 9.0))
        cw = min(cw, w)
        ch = h
        x0 = (w - cw) // 2
        y0 = 0
    else:
        ch = int(round(w * 9 / 16.0))
        ch = min(ch, h)
        cw = w
        x0 = 0
        y0 = (h - ch) // 2
    # keep NV12 even dimensions
    if cw % 2:
        cw -= 1
        x0 += 1
    if ch % 2:
        ch -= 1
        y0 += 1
    return x0, y0, cw, ch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gt', required=True)
    ap.add_argument('--images', required=True)
    ap.add_argument('--out-gt', required=True)
    ap.add_argument('--out-nv12', required=True)
    ap.add_argument('--out-list', required=True)
    ap.add_argument('--out-meta', required=True)
    ap.add_argument('--board-nv12-prefix', required=True)
    ap.add_argument('--frame', nargs=2, type=int, default=[864, 1536])
    args = ap.parse_args()
    FH, FW = args.frame
    os.makedirs(args.out_nv12, exist_ok=True)
    with open(args.gt, encoding='utf-8') as fh:
        gt = json.load(fh)
    coco = COCO(args.gt)
    imgs = {im['id']: im for im in gt['images']}
    anns_by_img = {}
    for ann in gt['annotations']:
        anns_by_img.setdefault(ann['image_id'], []).append(ann)
    new_images = []
    new_anns = []
    rows = []
    for idx, img_id in enumerate(sorted(imgs)):
        im = imgs[img_id]
        path = os.path.join(args.images, im['file_name'])
        bgr = cv2.imread(path)
        if bgr is None:
            raise SystemExit(f'missing image {path}')
        h, w = bgr.shape[:2]
        x0, y0, cw, ch = crop_16x9(h, w)
        crop = bgr[y0:y0 + ch, x0:x0 + cw]
        name = 'coco_' + os.path.splitext(im['file_name'])[0]
        frame = cv2.resize(crop, (FW, FH), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        nv = rgb_to_nv12(rgb)
        nv_path = os.path.join(args.out_nv12, name + '.nv12')
        nv.tofile(nv_path)
        rows.append({'name': name, 'nv12': args.board_nv12_prefix + '/' + name + '.nv12',
                     'source': im['file_name'], 'src_hw': [int(ch), int(cw)],
                     'crop_xywh': [int(x0), int(y0), int(cw), int(ch)]})
        new_images.append({'id': img_id, 'file_name': name + '.png',
                           'width': int(cw), 'height': int(ch)})
        for ann in anns_by_img.get(img_id, []):
            m = coco.annToMask(ann)
            mc = m[y0:y0 + ch, x0:x0 + cw]
            area = int(mc.sum())
            if area <= 0:
                continue
            ys, xs = np.nonzero(mc)
            bx0, bx1 = int(xs.min()), int(xs.max()) + 1
            by0, by1 = int(ys.min()), int(ys.max()) + 1
            rle = mask_utils.encode(np.asfortranarray(mc.astype(np.uint8)))
            rle['counts'] = rle['counts'].decode('utf-8')
            new_anns.append({'id': ann['id'], 'image_id': img_id,
                             'category_id': ann['category_id'],
                             'iscrowd': int(ann.get('iscrowd', 0)),
                             'area': area,
                             'bbox': [bx0, by0, bx1 - bx0, by1 - by0],
                             'segmentation': rle})
        if (idx + 1) % 50 == 0:
            print(f'{idx + 1}/{len(imgs)} images', flush=True)
    new_gt = {'info': gt.get('info', {}), 'licenses': gt.get('licenses', []),
              'images': new_images, 'annotations': new_anns,
              'categories': gt['categories']}
    with open(args.out_gt, 'w', encoding='utf-8') as fh:
        json.dump(new_gt, fh)
    with open(args.out_list, 'w', encoding='utf-8') as fh:
        for row in rows:
            fh.write(f"{row['name']}\t{row['nv12']}\n")
    with open(args.out_meta, 'w', encoding='utf-8') as fh:
        json.dump({'frame_hw': [FH, FW], 'protocol': '16:9 center crop',
                   'rows': rows}, fh, indent=2)
    print(f'wrote {len(new_images)} images, {len(new_anns)} anns, {len(rows)} NV12 -> {args.out_nv12}')


if __name__ == '__main__':
    main()