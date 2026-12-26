#!/usr/bin/env python3
"""Simulate a 4:3 center crop of a 16:9 camera frame (seg accuracy mitigation).

Protocol: COCO image -> 16:9 center crop (what a 16:9 camera sees) -> 4:3
center crop of that (the mitigation: letterbox a 4:3 frame into 640x640 so
the inner region is 640x480 instead of 640x360) -> upscale to 1152x864 NV12.
GT masks/boxes are transformed into the 1152x864 frame.  The production seg
letterbox of a 1152x864 frame yields inner 640x480, pad_top=80."""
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


def even_rect(x0, y0, w, h):
    if w % 2:
        w -= 1; x0 += 1
    if h % 2:
        h -= 1; y0 += 1
    return x0, y0, w, h


def crop_16x9(h, w):
    if w * 9 >= h * 16:
        cw = min(int(round(h * 16 / 9.0)), w); ch = h
        x0 = (w - cw) // 2; y0 = 0
    else:
        ch = min(int(round(w * 9 / 16.0)), h); cw = w
        x0 = 0; y0 = (h - ch) // 2
    return even_rect(x0, y0, cw, ch)


def crop_4x3_from_16x9(cw, ch):
    # center 4:3 rectangle inside a cw x ch (16:9) frame
    if cw * 3 >= ch * 4:
        w43 = int(round(ch * 4 / 3.0)); h43 = ch
        x0 = (cw - w43) // 2; y0 = 0
    else:
        h43 = int(round(cw * 3 / 4.0)); w43 = cw
        x0 = 0; y0 = (ch - h43) // 2
    return even_rect(x0, y0, w43, h43)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gt', required=True)
    ap.add_argument('--images', required=True)
    ap.add_argument('--out-gt', required=True)
    ap.add_argument('--out-nv12', required=True)
    ap.add_argument('--out-list', required=True)
    ap.add_argument('--out-meta', required=True)
    ap.add_argument('--board-nv12-prefix', required=True)
    ap.add_argument('--frame', nargs=2, type=int, default=[864, 1152])
    args = ap.parse_args()
    FH, FW = args.frame
    if FW * 3 != FH * 4:
        raise SystemExit('frame must be 4:3')
    os.makedirs(args.out_nv12, exist_ok=True)
    with open(args.gt, encoding='utf-8') as fh:
        gt = json.load(fh)
    coco = COCO(args.gt)
    imgs = {im['id']: im for im in gt['images']}
    anns_by_img = {}
    for ann in gt['annotations']:
        anns_by_img.setdefault(ann['image_id'], []).append(ann)
    new_images, new_anns, rows = [], [], []
    for idx, img_id in enumerate(sorted(imgs)):
        im = imgs[img_id]
        path = os.path.join(args.images, im['file_name'])
        bgr = cv2.imread(path)
        if bgr is None:
            raise SystemExit(f'missing image {path}')
        h, w = bgr.shape[:2]
        x16, y16, w16, h16 = crop_16x9(h, w)
        cx, cy, cw, ch = crop_4x3_from_16x9(w16, h16)
        fx, fy, fw, fh = x16 + cx, y16 + cy, cw, ch
        crop = bgr[fy:fy + fh, fx:fx + fw]
        name = 'coco_' + os.path.splitext(im['file_name'])[0]
        frame = cv2.resize(crop, (FW, FH), interpolation=cv2.INTER_LINEAR)
        nv = rgb_to_nv12(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        nv_path = os.path.join(args.out_nv12, name + '.nv12')
        nv.tofile(nv_path)
        rows.append({'name': name,
                     'nv12': args.board_nv12_prefix + '/' + name + '.nv12',
                     'source': im['file_name'], 'src_hw': [int(FH), int(FW)],
                     'crop16x9_xywh': [int(x16), int(y16), int(w16), int(h16)],
                     'crop43_xywh': [int(fx), int(fy), int(fw), int(fh)]})
        new_images.append({'id': img_id, 'file_name': name + '.png',
                           'width': int(FW), 'height': int(FH)})
        for ann in anns_by_img.get(img_id, []):
            m = coco.annToMask(ann)
            mc = m[fy:fy + fh, fx:fx + fw]
            if int(mc.sum()) <= 0:
                continue
            mm = cv2.resize(mc.astype(np.uint8), (FW, FH),
                            interpolation=cv2.INTER_NEAREST)
            area = int(mm.sum())
            if area <= 0:
                continue
            ys, xs = np.nonzero(mm)
            bx0, bx1 = int(xs.min()), int(xs.max()) + 1
            by0, by1 = int(ys.min()), int(ys.max()) + 1
            rle = mask_utils.encode(np.asfortranarray(mm))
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
        json.dump({'frame_hw': [FH, FW],
                   'protocol': '16:9 frame -> 4:3 center crop -> 1152x864 NV12',
                   'rows': rows}, fh, indent=2)
    print(f'wrote {len(new_images)} images, {len(new_anns)} anns, {len(rows)} NV12 -> {args.out_nv12}')


if __name__ == '__main__':
    main()