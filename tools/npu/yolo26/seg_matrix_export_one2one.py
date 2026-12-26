#!/usr/bin/env python3
"""Timebox: export a one2one-head YOLO26n-seg ONNX and FP16 RKNN (seg-matrix, ticket 19).

The checkpoint carries both one2many and one2one head weights.  Setting head.end2end=True
selects the one2one branch; postprocess is patched to a transpose so the graph stops at the
decoded-but-not-topK output (output0 [1,116,anchors]: xyxy boxes + sigmoid scores + mask
coeffs) and keeps prototypes as output1 — the CPU does topK + mask decode, no NMS.
This is the raw/decoded one2one contract analogous to the RKNN Model Zoo truncation, not the
end2end=True topK graph that reportedly crashes on RK3588.
"""
import argparse
import hashlib
import json
import shutil
import time
from importlib import metadata
from pathlib import Path


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--manifest", required=True)
    args = ap.parse_args()
    from ultralytics import YOLO

    t0 = time.time()
    model = YOLO(args.weights)
    head = model.model.model[-1]
    head.end2end = True
    head.postprocess = lambda x: x.permute(0, 2, 1)  # skip topK, restore [B,116,anchors]
    # nms=False tells the exporter to keep the end2end/one2one head selected by end2end=True;
    # without it the exporter resets model.end2end=False and silently exports one2many.
    onnx_path = Path(model.export(format="onnx", imgsz=args.imgsz, opset=19, simplify=True, nms=False))
    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    onnx_keep = out_dir / f"{args.tag}.onnx"
    shutil.copy2(onnx_path, onnx_keep)
    # ORT probe: output contract + top-score sanity
    import cv2
    import numpy as np
    import onnxruntime as ort

    img = cv2.imread("/home/yang/rknn232/coco/val2017/000000000139.jpg")
    h, w = img.shape[:2]
    scale = min(args.imgsz / w, args.imgsz / h)
    nw, nh = round(w * scale), round(h * scale)
    r = cv2.resize(img, (nw, nh))
    c = np.full((args.imgsz, args.imgsz, 3), 114, np.uint8)
    pl, pt = (args.imgsz - nw) // 2, (args.imgsz - nh) // 2
    c[pt:pt + nh, pl:pl + nw] = r
    x = cv2.cvtColor(c, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    x = np.transpose(x, (2, 0, 1))[None]
    so = ort.SessionOptions()
    so.intra_op_num_threads = 2
    so.inter_op_num_threads = 1
    sess = ort.InferenceSession(str(onnx_keep), so, providers=["CPUExecutionProvider"])
    outs = sess.run(None, {sess.get_inputs()[0].name: x})
    io = [(o.name, list(o.shape)) for o in sess.get_outputs()]
    det = np.asarray(outs[0]).reshape(116, -1)
    boxes, scores, coeffs = det[:4], det[4:84], det[84:116]
    anchors = det.shape[1]
    conf = scores.max(0)
    top = np.argsort(-conf)[:5]
    probe = {
        "image": "000000000139.jpg",
        "onnx": str(onnx_keep),
        "onnx_sha256": sha256_file(onnx_keep),
        "io": io,
        "output0_layout": "xyxy boxes + sigmoid scores + mask coeffs (one2one, no NMS/topK)",
        "anchors": int(anchors),
        "boxes_min_max": [float(boxes.min()), float(boxes.max())],
        "scores_max": float(scores.max()),
        "n_anchor_conf_gt_0.1": int((conf > 0.1).sum()),
        "n_anchor_conf_gt_0.01": int((conf > 0.01).sum()),
        "top5": {
            "anchors": top.tolist(),
            "conf": [round(float(conf[i]), 4) for i in top],
            "class": scores.argmax(0)[top].tolist(),
            "boxes_xyxy": [[round(float(v), 2) for v in boxes[:, i]] for i in top],
        },
    }
    # FP16 RKNN from the one2one ONNX
    from rknn.api import RKNN

    rk = RKNN(verbose=False)
    ret = rk.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform="rk3588")
    if ret != 0:
        raise SystemExit(f"rk.config failed: {ret}")
    ret = rk.load_onnx(model=str(onnx_keep))
    if ret != 0:
        raise SystemExit(f"rk.load_onnx failed: {ret}")
    ret = rk.build(do_quantization=False)
    if ret != 0:
        raise SystemExit(f"rk.build failed: {ret}")
    rknn_file = out_dir / f"{args.tag}-fp16.rknn"
    ret = rk.export_rknn(str(rknn_file))
    if ret != 0:
        raise SystemExit(f"rk.export_rknn failed: {ret}")
    manifest = {
        "tag": args.tag,
        "weights": args.weights,
        "weights_sha256": sha256_file(args.weights),
        "imgsz": args.imgsz,
        "head": "one2one(end2end=True, topK skipped)",
        "onnx": str(onnx_keep),
        "onnx_sha256": sha256_file(onnx_keep),
        "rknn_fp16": str(rknn_file),
        "rknn_fp16_sha256": sha256_file(rknn_file),
        "rknn_fp16_bytes": rknn_file.stat().st_size,
        "probe": probe,
        "environment": {"rknn_toolkit2": metadata.version("rknn-toolkit2"),
                        "ultralytics": metadata.version("ultralytics"),
                        "torch": metadata.version("torch")},
        "seconds": round(time.time() - t0, 1),
    }
    Path(args.manifest).write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
