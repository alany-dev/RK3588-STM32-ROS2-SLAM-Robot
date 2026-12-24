#!/usr/bin/env python3
"""Debug helper: compare raw outputs of an FP16 and an INT8 seg RKNN model."""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rknn_ctypes import RKNN


def letterbox(img, imgsz):
    h, w = img.shape[:2]
    scale = min(imgsz / w, imgsz / h)
    nw, nh = round(w * scale), round(h * scale)
    r = cv2.resize(img, (nw, nh))
    c = np.full((imgsz, imgsz, 3), 114, np.uint8)
    pl, pt = (imgsz - nw) // 2, (imgsz - nh) // 2
    c[pt:pt + nh, pl:pl + nw] = r
    return c, (nw, nh, pl, pt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--image", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    args = ap.parse_args()
    img = cv2.imread(args.image)
    canvas, lb = letterbox(img, args.imgsz)
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).reshape(1, args.imgsz, args.imgsz, 3)
    anchors = (args.imgsz // 8) ** 2 + (args.imgsz // 16) ** 2 + (args.imgsz // 32) ** 2
    proto = args.imgsz // 4
    for model in args.models:
        rk = RKNN(model)
        outs = rk.run(rgb)
        print("==", model, [o.size for o in outs])
        if len(outs) == 2:
            det = outs[0].reshape(116, anchors)
            boxes, scores, coeffs, proto_arr = det[:4], det[4:84], det[84:], outs[1]
        else:
            boxes, scores, coeffs = outs[0].reshape(4, anchors), outs[1].reshape(80, anchors), outs[2].reshape(32, anchors)
            proto_arr = outs[3]
        print("boxes", float(boxes.min()), float(boxes.max()), "p99", float(np.percentile(boxes, 99)))
        print("scores max", float(scores.max()), "p99.9", float(np.percentile(scores, 99.9)),
              "n>0.1", int((scores.max(0) > 0.1).sum()), "n>0.01", int((scores.max(0) > 0.01).sum()),
              "n>0.001", int((scores.max(0) > 0.001).sum()))
        print("coeffs", float(coeffs.min()), float(coeffs.max()), float(np.abs(coeffs).mean()))
        print("proto", float(proto_arr.min()), float(proto_arr.max()), float(proto_arr.mean()), float(proto_arr.std()))
        conf = scores.max(0)
        top = np.argsort(-conf)[:5]
        print("top5 anchors", top.tolist(), "conf", [round(float(conf[i]), 4) for i in top],
              "cls", scores.argmax(0)[top].tolist(), "box", [[round(float(v), 2) for v in boxes[:, i]] for i in top])
        rk.close()


if __name__ == "__main__":
    main()
