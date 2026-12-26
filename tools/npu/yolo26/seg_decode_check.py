#!/usr/bin/env python3
"""Compare the C++ seg_decode reference against eval_seg_board.py.

Two kinds of checks:
  synthetic  - deterministic det/proto fixtures (f16 NHWC and f32 NCHW) exercise
               conf/NMS/max_det/letterbox/mask/edge cases.
  real       - board images: C++ runs the RKNN model with native NHWC outputs,
               dumps the raw f16 outputs as fixtures, decodes them, and compares
               to (a) the Python reference decoder on the *same* native dumps and
               (b) eval_seg_board.py's standard-API result for the same images.

Usage on RK3588 (cwd = t19-bench, from vmware via ssh):
  python3 seg_decode_check.py synthetic --cpp ./seg_decode_test --work check/synth
  python3 seg_decode_check.py real --cpp ./seg_decode_test \
      --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn \
      --images /home/cat/work/npu-bench/val2017 \
      --list /home/cat/work/npu-bench/subset/image_list.txt \
      --limit 24 --work check/real
"""
import argparse
import base64
import json
import os
import subprocess
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval_seg_board as ref  # noqa: E402

CAT_TO_CLS = {int(c): i for i, c in enumerate(ref.COCO_CAT_IDS)}


def load_f16(path, shape):
    return np.fromfile(path, dtype=np.float16).astype(np.float32).reshape(shape)


def rle_decode(counts, h, w):
    counts = np.asarray(counts, dtype=np.int64)
    total = int(h) * int(w)
    if counts.size == 0:
        return np.zeros((h, w), dtype=bool)
    vals = (np.arange(counts.size) % 2) == 1
    flat = np.repeat(vals, counts)
    if flat.size < total:
        flat = np.concatenate([flat, np.zeros(total - flat.size, dtype=bool)])
    return flat[:total].reshape((h, w), order="F")


def ref_from_native(det_f16, proto_nhwc_f16, h, w, lb, conf=0.001, iou=0.7, max_det=300,
                    quantize_half=True):
    """Run eval_seg_board.postprocess on native-layout fixtures.

    det_f16: (116, 8400) channel-major; proto_nhwc_f16: (160,160,32).
    quantize_half=True rounds the inputs through float16 first (f16 fixtures);
    False uses the float32 values as-is (f32 fixtures).
    """
    if quantize_half:
        det = np.asarray(det_f16, dtype=np.float16).astype(np.float32)
        proto = np.asarray(proto_nhwc_f16, dtype=np.float16).astype(np.float32).transpose(2, 0, 1)
    else:
        det = np.asarray(det_f16, dtype=np.float32)
        proto = np.asarray(proto_nhwc_f16, dtype=np.float32).transpose(2, 0, 1)
    outs = [det.reshape(-1), proto.reshape(-1)]
    dets = ref.postprocess(outs, (h, w), lb, conf_thres=conf, iou_thres=iou, max_det=max_det)
    out = []
    for d in dets:
        x, y, bw, bh = d["bbox"]
        out.append({
            "cls": CAT_TO_CLS[int(d["category_id"])],
            "score": float(d["score"]),
            "x1": float(x),
            "y1": float(y),
            "x2": float(x + bw),
            "y2": float(y + bh),
            "rle": d["segmentation"]["counts"],
            "size": d["segmentation"]["size"],
        })
    return out


def ref_from_std_json(path, image_id):
    dets = json.load(open(path))
    out = []
    for d in dets:
        if d.get("image_id") != image_id:
            continue
        x, y, bw, bh = d["bbox"]
        out.append({
            "cls": CAT_TO_CLS[int(d["category_id"])],
            "score": float(d["score"]),
            "x1": float(x),
            "y1": float(y),
            "x2": float(x + bw),
            "y2": float(y + bh),
            "rle": d["segmentation"]["counts"],
            "size": d["segmentation"]["size"],
        })
    return out


def unpack_cpp_mask(d):
    x0, y0, w, h = [int(v) for v in d["mask_rect"]]
    raw = base64.b64decode(d["mask_b64"])
    stride = (w + 7) // 8
    if w == 0 or h == 0:
        return x0, y0, w, h, np.zeros((h, w), dtype=bool)
    bits = np.unpackbits(np.frombuffer(raw, dtype=np.uint8), bitorder="little")
    bits = bits[: stride * 8 * h].reshape(h, stride * 8)[:, :w].astype(bool)
    return x0, y0, w, h, bits


def box_iou(a, b):
    xx1 = max(a["x1"], b["x1"])
    yy1 = max(a["y1"], b["y1"])
    xx2 = min(a["x2"], b["x2"])
    yy2 = min(a["y2"], b["y2"])
    inter = max(0.0, xx2 - xx1) * max(0.0, yy2 - yy1)
    ai = max(0.0, (a["x2"] - a["x1"]) * (a["y2"] - a["y1"]))
    bi = max(0.0, (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]))
    return inter / (ai + bi - inter + 1e-12)


def compare(py_dets, cpp_dets, h, w, match_iou=0.99):
    used = [False] * len(cpp_dets)
    matched = []
    unmatched_py = []
    order = sorted(range(len(py_dets)), key=lambda i: -py_dets[i]["score"])
    for pi in order:
        p = py_dets[pi]
        best = -1
        best_iou = 0.0
        for ci, c in enumerate(cpp_dets):
            if used[ci] or c["cls"] != p["cls"]:
                continue
            iou = box_iou(p, c)
            if iou > best_iou:
                best_iou = iou
                best = ci
        if best >= 0 and best_iou >= match_iou:
            used[best] = True
            matched.append((pi, best))
        else:
            unmatched_py.append(pi)
    unmatched_cpp = [i for i, u in enumerate(used) if not u]

    max_score = 0.0
    max_box = 0.0
    masks_compared = 0
    rect_mismatch = 0
    diff_pairs = 0
    diff_total = 0
    diff_max = 0
    pixels_compared = 0
    ious = []
    py_masks = {}

    def py_mask_of(pi):
        if pi not in py_masks:
            d = py_dets[pi]
            py_masks[pi] = rle_decode(d["rle"], h, w)
        return py_masks[pi]

    for pi, ci in matched:
        p = py_dets[pi]
        c = cpp_dets[ci]
        max_score = max(max_score, abs(p["score"] - c["score"]))
        max_box = max(max_box, abs(p["x1"] - c["x1"]), abs(p["y1"] - c["y1"]),
                      abs(p["x2"] - c["x2"]), abs(p["y2"] - c["y2"]))
        x0, y0, mw, mh, cbits = unpack_cpp_mask(c)
        pm = py_mask_of(pi)
        if (mw, mh) == (0, 0):
            continue
        px0 = int(np.ceil(p["x1"]))
        py0 = int(np.ceil(p["y1"]))
        px1 = int(np.ceil(p["x2"]))
        py1 = int(np.ceil(p["y2"]))
        px0 = max(0, min(w, px0))
        py0 = max(0, min(h, py0))
        px1 = max(0, min(w, px1))
        py1 = max(0, min(h, py1))
        if (x0, y0, mw, mh) != (px0, py0, px1 - px0, py1 - py0):
            rect_mismatch += 1
            # full mask fallback
            full = np.zeros((h, w), dtype=bool)
            full[y0:y0 + mh, x0:x0 + mw] = cbits
            other = pm
        else:
            full = cbits
            other = pm[y0:y0 + mh, x0:x0 + mw]
            # if Python box rect agrees, compare on the rect only
            inter = np.count_nonzero(full & other)
            union = np.count_nonzero(full | other)
            iou = float(inter / union) if union else 1.0
            ious.append(iou)
            d = int(np.count_nonzero(full != other))
            masks_compared += 1
            pixels_compared += mw * mh
            diff_total += d
            diff_max = max(diff_max, d)
            if d:
                diff_pairs += 1
            continue
        inter = np.count_nonzero(full & other)
        union = np.count_nonzero(full | other)
        iou = float(inter / union) if union else 1.0
        ious.append(iou)
        d = int(np.count_nonzero(full != other))
        masks_compared += 1
        pixels_compared += h * w
        diff_total += d
        diff_max = max(diff_max, d)
        if d:
            diff_pairs += 1

    return {
        "py_dets": len(py_dets),
        "cpp_dets": len(cpp_dets),
        "matched": len(matched),
        "unmatched_py": len(unmatched_py),
        "unmatched_cpp": len(unmatched_cpp),
        "max_score_absdiff": max_score,
        "max_box_absdiff": max_box,
        "masks_compared": masks_compared,
        "mask_rect_mismatch": rect_mismatch,
        "mask_diff_pairs": diff_pairs,
        "mask_pixel_diff_total": diff_total,
        "mask_pixel_diff_max": diff_max,
        "mask_iou_mean": float(np.mean(ious)) if ious else None,
        "mask_iou_min": float(np.min(ious)) if ious else None,
        "mask_pixels_compared": int(pixels_compared),
        "unmatched_py_examples": [
            {"cls": py_dets[i]["cls"], "score": py_dets[i]["score"],
             "box": [py_dets[i]["x1"], py_dets[i]["y1"], py_dets[i]["x2"], py_dets[i]["y2"]]}
            for i in unmatched_py[:5]],
    }


def aggregate(per_image):
    keys_int = ["py_dets", "cpp_dets", "matched", "unmatched_py", "unmatched_cpp",
                "masks_compared", "mask_rect_mismatch", "mask_diff_pairs",
                "mask_pixel_diff_total", "mask_pixels_compared"]
    agg = {"images": len(per_image)}
    for k in keys_int:
        agg[k] = int(sum(r[k] for r in per_image))
    agg["max_score_absdiff"] = max([r["max_score_absdiff"] for r in per_image] or [0.0])
    agg["max_box_absdiff"] = max([r["max_box_absdiff"] for r in per_image] or [0.0])
    agg["mask_pixel_diff_max"] = max([r["mask_pixel_diff_max"] for r in per_image] or [0])
    mins = [r["mask_iou_min"] for r in per_image if r["mask_iou_min"] is not None]
    means = [r["mask_iou_mean"] for r in per_image if r["mask_iou_mean"] is not None]
    agg["mask_iou_min"] = min(mins) if mins else None
    agg["mask_iou_mean"] = float(np.mean(means)) if means else None
    return agg


def make_synthetic(work):
    rng = np.random.default_rng(1234)
    anchors = 8400
    nc = 80
    n_coeff = 32
    det = np.zeros((4 + nc + n_coeff, anchors), dtype=np.float32)
    proto = rng.standard_normal((n_coeff, 160, 160)).astype(np.float32) * 0.8
    # random mask coefficients for every anchor (nonzero logits); specific anchors below
    # override them to test the all-zero-mask and NaN-coeff paths.
    det[4 + nc:4 + nc + n_coeff, :] = (
        rng.standard_normal((n_coeff, anchors)).astype(np.float32) * 0.2)
    h, w = 864, 1536
    lb = (640, 360, 0, 140)  # letterbox 1536x864 -> 640x360 content, pad_top 140

    def set_box(anchor, cx, cy, bw, bh):
        det[0, anchor] = cx
        det[1, anchor] = cy
        det[2, anchor] = bw
        det[3, anchor] = bh

    # 400 non-overlapping class-0 boxes in the content region -> triggers max_det=300.
    k = 0
    for r in range(10):
        for c in range(40):
            cx = 15.0 + 15.0 * c
            cy = 150.0 + 30.0 * r
            set_box(k, cx, cy, 12.0, 12.0)
            det[4 + 0, k] = 0.1 + 0.002 * k
            k += 1
    # duplicates (same class, IoU>0.7) that NMS must suppress
    for j in range(20):
        a = 500 + j
        set_box(a, 15.0 + 15.0 * (j % 40), 150.0 + 30.0 * (j // 40), 12.0, 12.0)
        det[4 + 0, a] = 0.05 + 0.001 * j
    # overlapping boxes of another class (class-aware NMS keeps both)
    for j in range(10):
        a = 600 + j
        set_box(a, 15.0 + 15.0 * j, 450.0, 60.0, 60.0)
        det[4 + 1, a] = 0.95 - 0.01 * j
    # all-zero mask coeffs -> after NMS mask is empty and the detection is dropped
    set_box(700, 100.0, 480.0, 40.0, 40.0)
    det[4 + 2, 700] = 0.99
    det[4 + nc:4 + nc + n_coeff, 700] = 0.0
    # non-finite edge cases
    set_box(701, float("nan"), 200.0, 20.0, 20.0)
    det[4 + 3, 701] = 0.99
    set_box(702, 200.0, 200.0, float("inf"), 20.0)
    det[4 + 3, 702] = 0.99
    set_box(703, 200.0, 200.0, 20.0, 20.0)
    det[4 + 3, 703] = 0.99
    det[4 + nc + 5, 703] = float("nan")
    # outside / tiny boxes
    set_box(704, -100.0, -100.0, 10.0, 10.0)
    det[4 + 4, 704] = 0.9
    set_box(705, 50.0, 200.0, 0.5, 0.5)
    det[4 + 4, 705] = 0.9

    os.makedirs(work, exist_ok=True)
    det16 = det.astype(np.float16)
    proto16 = proto.transpose(1, 2, 0).astype(np.float16)  # NHWC
    det16.tofile(os.path.join(work, "det_f16.bin"))
    proto16.tofile(os.path.join(work, "proto_nhwc_f16.bin"))
    det.astype(np.float32).tofile(os.path.join(work, "det_f32.bin"))
    proto.astype(np.float32).tofile(os.path.join(work, "proto_nchw_f32.bin"))
    meta = {
        "img_h": h, "img_w": w, "new_w": lb[0], "new_h": lb[1], "pad_l": lb[2], "pad_t": lb[3],
        "anchors": anchors, "proto_h": 160, "proto_w": 160, "nc": nc, "n_coeff": n_coeff,
        "input_size": 640,
    }
    json.dump(meta, open(os.path.join(work, "meta.json"), "w"), indent=2)
    return det16, proto16, meta


def run_cpp(cpp, args):
    cmd = [cpp] + args
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print("CMD FAILED:", " ".join(cmd), file=sys.stderr)
        print(r.stdout[-2000:], file=sys.stderr)
        print(r.stderr[-4000:], file=sys.stderr)
        raise SystemExit(1)
    return r.stdout


def cpp_decode_fixture(cpp, work, det, proto, det_type, proto_type, layout, out_name, meta):
    outp = os.path.join(work, out_name)
    run_cpp(cpp, ["decode",
                  "--det-file", os.path.join(work, det),
                  "--proto-file", os.path.join(work, proto),
                  "--src-w", str(meta["img_w"]), "--src-h", str(meta["img_h"]),
                  "--new-w", str(meta["new_w"]), "--new-h", str(meta["new_h"]),
                  "--pad-l", str(meta["pad_l"]), "--pad-t", str(meta["pad_t"]),
                  "--anchors", str(meta["anchors"]),
                  "--proto-h", str(meta["proto_h"]), "--proto-w", str(meta["proto_w"]),
                  "--nc", str(meta["nc"]), "--n-coeff", str(meta["n_coeff"]),
                  "--input-size", str(meta["input_size"]),
                  "--det-type", det_type, "--proto-type", proto_type,
                  "--proto-layout", layout, "--image-id", "synthetic",
                  "--out", outp])
    return json.load(open(outp))


def cmd_synthetic(args):
    work = args.work
    os.makedirs(work, exist_ok=True)
    det16, proto16, meta = make_synthetic(work)
    # Python references on exactly the same f16/f32 values.
    ref16 = ref_from_native(det16, proto16, meta["img_h"], meta["img_w"],
                            (meta["new_w"], meta["new_h"], meta["pad_l"], meta["pad_t"]))
    det32 = np.fromfile(os.path.join(work, "det_f32.bin"), dtype=np.float32).reshape(
        meta["nc"] + meta["n_coeff"] + 4, meta["anchors"])
    proto32_nchw = np.fromfile(os.path.join(work, "proto_nchw_f32.bin"), dtype=np.float32).reshape(
        meta["n_coeff"], meta["proto_h"], meta["proto_w"])
    ref32 = ref_from_native(det32, proto32_nchw.transpose(1, 2, 0),
                            meta["img_h"], meta["img_w"],
                            (meta["new_w"], meta["new_h"], meta["pad_l"], meta["pad_t"]),
                            quantize_half=False)
    cpp16 = cpp_decode_fixture(args.cpp, work, "det_f16.bin", "proto_nhwc_f16.bin", "f16", "f16",
                               "nhwc", "cpp_f16.json", meta)["dets"]
    cpp32 = cpp_decode_fixture(args.cpp, work, "det_f32.bin", "proto_nchw_f32.bin", "f32", "f32",
                               "nchw", "cpp_f32.json", meta)["dets"]
    res = {
        "f16_nhwc": compare(ref16, cpp16, meta["img_h"], meta["img_w"]),
        "f32_nchw": compare(ref32, cpp32, meta["img_h"], meta["img_w"]),
        "py_f16_meta": {"n": len(ref16)},
        "py_f32_meta": {"n": len(ref32)},
    }
    json.dump(res, open(os.path.join(work, "synthetic_compare.json"), "w"), indent=2)
    print(json.dumps(res, indent=2))
    return 0


def prepare_inputs(images_dir, list_path, limit, work):
    inputs_dir = os.path.join(work, "inputs")
    os.makedirs(inputs_dir, exist_ok=True)
    rows = []
    with open(list_path) as fh:
        for line in fh:
            parts = line.strip().split()
            if len(parts) >= 4:
                rows.append((parts[0], int(parts[1]), int(parts[2]), int(parts[3])))
    if limit:
        rows = rows[:limit]
    cpp_list = os.path.join(work, "cpp_inputs.txt")
    with open(cpp_list, "w") as out:
        for fname, image_id, w, h in rows:
            img = cv2.imread(os.path.join(images_dir, fname))
            if img is None:
                raise SystemExit("missing image " + fname)
            canvas, lb = ref.letterbox(img, 640)
            rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
            rgb_path = os.path.join(inputs_dir, str(image_id) + ".rgb")
            rgb.tofile(rgb_path)
            out.write("%s %d %d %d\n" % (rgb_path, image_id, img.shape[1], img.shape[0]))
    return rows, cpp_list


def cmd_real(args):
    work = args.work
    os.makedirs(work, exist_ok=True)
    os.makedirs(os.path.join(work, "cpp"), exist_ok=True)
    os.makedirs(os.path.join(work, "raw"), exist_ok=True)
    rows, cpp_list = prepare_inputs(args.images, args.list, args.limit, work)
    run_cpp(args.cpp, ["run", "--model", args.model, "--input-list", cpp_list,
                       "--out-dir", os.path.join(work, "cpp"),
                       "--dump-dir", os.path.join(work, "raw"),
                       "--limit", str(len(rows))])
    per_native = []
    per_image_native = []
    for fname, image_id, w, h in rows:
        raw = os.path.join(work, "raw")
        meta = json.load(open(os.path.join(raw, str(image_id) + ".meta.json")))
        det_path = os.path.join(raw, meta["det_file"])
        proto_path = os.path.join(raw, meta["proto_file"])
        det = load_f16(det_path, (meta["rows"], meta["anchors"]))
        proto = load_f16(proto_path, (meta["proto_h"], meta["proto_w"], meta["n_coeff"]))
        py_dets = ref_from_native(det, proto, meta["src_h"], meta["src_w"],
                                  (meta["new_w"], meta["new_h"], meta["pad_l"], meta["pad_t"]))
        cpp = json.load(open(os.path.join(work, "cpp", str(image_id) + ".json")))
        res = compare(py_dets, cpp["dets"], meta["src_h"], meta["src_w"])
        res["image_id"] = image_id
        per_native.append(res)
        per_image_native.append(res)
        if len(per_native) % 4 == 0:
            print("  native compare %d/%d" % (len(per_native), len(rows)), file=sys.stderr, flush=True)
    native_summary = {"kind": "cpp_native_vs_python_native_same_fixture",
                      "aggregate": aggregate(per_native), "per_image": per_image_native}
    json.dump(native_summary, open(os.path.join(work, "native_compare.json"), "w"), indent=2)

    # Python standard-API reference on the same subset (eval_seg_board.py).
    subset_list = os.path.join(work, "subset_list.txt")
    with open(subset_list, "w") as f:
        for fname, image_id, w, h in rows:
            f.write("%s %d %d %d\n" % (fname, image_id, w, h))
    py_std_out = os.path.join(work, "py_std_seg.json")
    eval_script = os.path.join(HERE, "eval_seg_board.py")
    cmd = [sys.executable, eval_script, "--model", args.model, "--images", args.images,
           "--list", subset_list, "--out", py_std_out]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout[-2000:], r.stderr[-4000:], file=sys.stderr)
        raise SystemExit("eval_seg_board.py failed")
    per_std = []
    per_image_std = []
    for fname, image_id, w, h in rows:
        py_dets = ref_from_std_json(py_std_out, image_id)
        cpp = json.load(open(os.path.join(work, "cpp", str(image_id) + ".json")))
        res = compare(py_dets, cpp["dets"], h, w)
        res["image_id"] = image_id
        per_std.append(res)
        per_image_std.append(res)
    std_summary = {"kind": "cpp_native_vs_python_standard_api",
                   "aggregate": aggregate(per_std), "per_image": per_image_std}
    json.dump(std_summary, open(os.path.join(work, "std_compare.json"), "w"), indent=2)
    summary = {
        "images": len(rows),
        "model": args.model,
        "native_vs_python_native": native_summary["aggregate"],
        "cpp_native_vs_python_standard": std_summary["aggregate"],
    }
    json.dump(summary, open(os.path.join(work, "real_compare_summary.json"), "w"), indent=2)
    print(json.dumps(summary, indent=2))
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)
    sp = sub.add_parser("synthetic")
    sp.add_argument("--cpp", required=True)
    sp.add_argument("--work", required=True)
    sp.set_defaults(func=cmd_synthetic)
    rp = sub.add_parser("real")
    rp.add_argument("--cpp", required=True)
    rp.add_argument("--model", required=True)
    rp.add_argument("--images", required=True)
    rp.add_argument("--list", required=True)
    rp.add_argument("--limit", type=int, default=24)
    rp.add_argument("--work", required=True)
    rp.set_defaults(func=cmd_real)
    args = ap.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
