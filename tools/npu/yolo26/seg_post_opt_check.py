#!/usr/bin/env python3
"""Correctness check for seg_decode optimization variants vs Python reference.

Compares C++ seg_decode_test outputs (default reference and optimization variants)
on the real board fixtures (NYU 1536x864 + 24 COCO val2017 native f16 dumps) against
the Python reference (eval_seg_board.postprocess via seg_decode_check.ref_from_native).

For variants whose masks live in model (640 canvas) or proto (160) space, the
image-space mask is reconstructed with the same bilinear coordinate maps the
reference uses, thresholded at 0.5, and compared with the Python image mask.
Also reports variant-grid IoU by bilinearly down-sampling the Python reference mask.
"""
import argparse
import base64
import glob
import json
import math
import os
import subprocess
import sys
import time

import numpy as np


def unpack_cpp_mask(d):
    x0, y0, w, h = [int(v) for v in d["mask_rect"]]
    raw = base64.b64decode(d["mask_b64"])
    if w <= 0 or h <= 0:
        return x0, y0, w, h, np.zeros((h, w), dtype=bool)
    stride = (w + 7) // 8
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


def match_dets(py_dets, cpp_dets, match_iou=0.99):
    used = [False] * len(cpp_dets)
    matched = []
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
    unmatched_cpp = [i for i, u in enumerate(used) if not u]
    return matched, unmatched_cpp


def map_coord_scalar(d, src_n, scale):
    fx = float(np.float32((float(d) + 0.5) * scale - 0.5))
    s = int(math.floor(fx))
    a = fx - float(s)
    if s < 0:
        s = 0
        a = 0.0
    if s >= src_n - 1:
        s = src_n - 1
        a = 0.0
    return s, min(s + 1, src_n - 1), a


def map_coord_axis(coords, src_n, scale):
    fx = ((coords.astype(np.float64) + 0.5) * scale - 0.5).astype(np.float32)
    raw_s = np.floor(fx).astype(np.int64)
    aa = (fx - raw_s).astype(np.float32)
    low = raw_s < 0
    high = raw_s >= src_n - 1
    s = np.where(low, 0, raw_s)
    s = np.where(high, src_n - 1, s)
    a = np.where(low | high, np.float32(0.0), aa).astype(np.float32)
    s1 = np.minimum(s + 1, src_n - 1)
    return s.astype(np.int64), s1.astype(np.int64), a


def sample_bilinear(src, x, y):
    h, w = src.shape
    xs = np.clip(x, 0, w - 1).astype(np.float32)
    ys = np.clip(y, 0, h - 1).astype(np.float32)
    x0 = np.floor(xs).astype(np.int32)
    y0 = np.floor(ys).astype(np.int32)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    ax = (xs - x0).astype(np.float32)
    ay = (ys - y0).astype(np.float32)
    v00 = src[y0, x0].astype(np.float32)
    v01 = src[y0, x1].astype(np.float32)
    v10 = src[y1, x0].astype(np.float32)
    v11 = src[y1, x1].astype(np.float32)
    top = v00 + ax * (v01 - v00)
    bot = v10 + ax * (v11 - v10)
    return top + ay * (bot - top)


def sample_outer(src, x1d, y1d):
    x = x1d[None, :]
    y = y1d[:, None]
    return sample_bilinear(src, x, y)


def iou_stats(a, b):
    inter = int(np.count_nonzero(a & b))
    union = int(np.count_nonzero(a | b))
    iou = float(inter / union) if union else 1.0
    diff = int(np.count_nonzero(a != b))
    return iou, diff, int(a.size)


def recon_variant_to_image(vdet, mask_bits, meta, box):
    w, h = int(meta["src_w"]), int(meta["src_h"])
    new_w, new_h = int(meta["new_w"]), int(meta["new_h"])
    pad_l, pad_t = int(meta["pad_l"]), int(meta["pad_t"])
    proto_w, proto_h = int(meta["proto_w"]), int(meta["proto_h"])
    input_w, input_h = int(meta["input_w"]), int(meta["input_h"])
    x0 = max(0, int(math.ceil(box["x1"])))
    x1i = min(w, int(math.ceil(box["x2"])))
    y0 = max(0, int(math.ceil(box["y1"])))
    y1i = min(h, int(math.ceil(box["y2"])))
    if x1i <= x0 or y1i <= y0:
        return None
    scale2_x = float(new_w) / float(w)
    scale2_y = float(new_h) / float(h)
    ix = np.arange(x0, x1i, dtype=np.float32)
    iy = np.arange(y0, y1i, dtype=np.float32)
    fx2 = ((ix.astype(np.float64) + 0.5) * scale2_x - 0.5).astype(np.float32)
    fy2 = ((iy.astype(np.float64) + 0.5) * scale2_y - 0.5).astype(np.float32)
    space = vdet.get("mask_space", "image")
    mx0, my0, mw, mh = [int(v) for v in vdet["mask_rect"]]
    if space == "image":
        # Not used here (direct compare path).
        return None
    if space == "model":
        ix_min = mx0 - pad_l
        iy_min = my0 - pad_t
        xloc = np.clip(fx2, 0, new_w - 1) - ix_min
        yloc = np.clip(fy2, 0, new_h - 1) - iy_min
        vals = sample_outer(mask_bits.astype(np.float32), xloc, yloc)
        return vals > 0.5
    if space == "proto":
        scale1_x = float(proto_w) / float(input_w)
        scale1_y = float(proto_h) / float(input_h)
        ix_min = map_coord_scalar(x0, new_w, scale2_x)[0]
        ix_max = map_coord_scalar(x1i - 1, new_w, scale2_x)[1]
        iy_min = map_coord_scalar(y0, new_h, scale2_y)[0]
        iy_max = map_coord_scalar(y1i - 1, new_h, scale2_y)[1]
        cw = ix_max - ix_min + 1
        ch = iy_max - iy_min + 1
        cxs = pad_l + ix_min + np.arange(cw, dtype=np.int64)
        cys = pad_t + iy_min + np.arange(ch, dtype=np.int64)
        sx0, sx1, ax = map_coord_axis(cxs, proto_w, scale1_x)
        sy0, sy1, ay = map_coord_axis(cys, proto_h, scale1_y)
        # Relative to the stored proto mask rect (px0,py0).
        px0, py0 = mx0, my0
        rx0 = np.clip(sx0 - px0, 0, mw - 1)
        rx1 = np.clip(sx1 - px0, 0, mw - 1)
        ry0 = np.clip(sy0 - py0, 0, mh - 1)
        ry1 = np.clip(sy1 - py0, 0, mh - 1)
        m = mask_bits.astype(np.float32)
        # canvas_float[j, i] = bilinear of proto mask at canvas support grid
        a0 = (1.0 - ay)[:, None]
        a1 = ay[:, None]
        b0 = (1.0 - ax)[None, :]
        b1 = ax[None, :]
        canvas = (
            a0 * b0 * m[ry0[:, None], rx0[None, :]]
            + a0 * b1 * m[ry0[:, None], rx1[None, :]]
            + a1 * b0 * m[ry1[:, None], rx0[None, :]]
            + a1 * b1 * m[ry1[:, None], rx1[None, :]]
        ).astype(np.float32)
        xloc = np.clip(fx2, 0, new_w - 1) - ix_min
        yloc = np.clip(fy2, 0, new_h - 1) - iy_min
        vals = sample_outer(canvas, xloc, yloc)
        return vals > 0.5
    raise ValueError("unknown mask_space " + str(space))


def downsample_ref_to_variant(vdet, mask_bits, ref_full, meta):
    """Reference (image-space binary) sampled bilinearly at variant mask pixels."""
    w, h = int(meta["src_w"]), int(meta["src_h"])
    new_w, new_h = int(meta["new_w"]), int(meta["new_h"])
    pad_l, pad_t = int(meta["pad_l"]), int(meta["pad_t"])
    proto_w, proto_h = int(meta["proto_w"]), int(meta["proto_h"])
    input_w, input_h = int(meta["input_w"]), int(meta["input_h"])
    scale2_x = float(new_w) / float(w)
    scale2_y = float(new_h) / float(h)
    scale1_x = float(proto_w) / float(input_w)
    scale1_y = float(proto_h) / float(input_h)
    mx0, my0, mw, mh = [int(v) for v in vdet["mask_rect"]]
    space = vdet.get("mask_space", "image")
    if space == "model":
        u = np.arange(mw, dtype=np.float32)
        v = np.arange(mh, dtype=np.float32)
        fx2 = (mx0 - pad_l) + u
        fy2 = (my0 - pad_t) + v
        ix = (fx2.astype(np.float64) + 0.5) / scale2_x - 0.5
        iy = (fy2.astype(np.float64) + 0.5) / scale2_y - 0.5
        sampled = sample_outer(ref_full.astype(np.float32), ix.astype(np.float32),
                               iy.astype(np.float32)) > 0.5
        return sampled
    if space == "proto":
        u = np.arange(mw, dtype=np.float32)
        v = np.arange(mh, dtype=np.float32)
        p = mx0 + u
        q = my0 + v
        ixr = (p.astype(np.float64) + 0.5) / scale1_x - 0.5 - pad_l
        iyr = (q.astype(np.float64) + 0.5) / scale1_y - 0.5 - pad_t
        ix = (ixr + 0.5) / scale2_x - 0.5
        iy = (iyr + 0.5) / scale2_y - 0.5
        sampled = sample_outer(ref_full.astype(np.float32), ix.astype(np.float32),
                               iy.astype(np.float32)) > 0.5
        return sampled
    return None


def rle_decode(counts, h, w):
    from seg_decode_check import rle_decode as rd
    return rd(counts, h, w)


def run_decode(cpp, fixture, meta, extra_args, out_path):
    rows = int(meta["rows"])
    nc = int(meta["nc"])
    n_coeff = int(meta["n_coeff"])
    cmd = [
        cpp, "decode",
        "--det-file", fixture["det"], "--proto-file", fixture["proto"],
        "--src-w", str(meta["src_w"]), "--src-h", str(meta["src_h"]),
        "--new-w", str(meta["new_w"]), "--new-h", str(meta["new_h"]),
        "--pad-l", str(meta["pad_l"]), "--pad-t", str(meta["pad_t"]),
        "--anchors", str(meta["anchors"]),
        "--proto-h", str(meta["proto_h"]), "--proto-w", str(meta["proto_w"]),
        "--nc", str(nc), "--n-coeff", str(n_coeff),
        "--input-size", str(meta["input_w"]),
        "--det-type", "f16", "--proto-type", "f16", "--proto-layout", "nhwc",
        "--image-id", meta["image_id"], "--out", out_path,
    ] + extra_args
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("decode failed: " + " ".join(cmd) + "\n" + r.stderr[-2000:])
    return json.load(open(out_path))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cpp", required=True)
    ap.add_argument("--ref-module-dir", required=True)
    ap.add_argument("--nyu-dir", required=True)
    ap.add_argument("--coco-dir", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--variants", default="default")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    sys.path.insert(0, args.ref_module_dir)
    import seg_decode_check as chk  # noqa: E402

    ALL_VARIANTS = {
        "base": [],
        "fast_image": ["--fast-bilinear", "1", "--warmup", "1"],
        "simd_image": ["--simd", "1", "--warmup", "1"],
        "v5_image": ["--reuse-output", "1", "--fast-bilinear", "1", "--simd", "1",
                     "--warmup", "1"],
        "v3_model": ["--mask-mode", "model", "--reuse-output", "1", "--fast-bilinear", "1",
                     "--simd", "1", "--warmup", "1"],
        "v2_proto": ["--mask-mode", "proto", "--reuse-output", "1", "--fast-bilinear", "1",
                     "--simd", "1", "--warmup", "1"],
        "conf025_image": ["--conf", "0.25", "--reuse-output", "1", "--fast-bilinear", "1",
                          "--simd", "1", "--warmup", "1"],
        "conf025_model": ["--conf", "0.25", "--mask-mode", "model", "--reuse-output", "1",
                          "--fast-bilinear", "1", "--simd", "1", "--warmup", "1"],
        "conf025_proto": ["--conf", "0.25", "--mask-mode", "proto", "--reuse-output", "1",
                          "--fast-bilinear", "1", "--simd", "1", "--warmup", "1"],
    }
    names = list(ALL_VARIANTS.keys()) if args.variants == "default" else args.variants.split(",")
    run_names = list(dict.fromkeys(["base"] + names))  # base is the vs-C++ reference
    os.makedirs(args.work, exist_ok=True)

    fixtures = []
    for d in [args.nyu_dir, args.coco_dir]:
        for mp in sorted(glob.glob(os.path.join(d, "*.meta.json"))):
            meta = json.load(open(mp))
            raw_dir = os.path.dirname(mp)
            fixtures.append({
                "meta": meta,
                "det": os.path.join(raw_dir, meta["det_file"]),
                "proto": os.path.join(raw_dir, meta["proto_file"]),
            })
    fixture_results = {n: [] for n in names}
    t_start = time.time()
    for fi, fx in enumerate(fixtures):
        meta = fx["meta"]
        iid = str(meta["image_id"])
        det16 = chk.load_f16(fx["det"], (meta["rows"], meta["anchors"]))
        proto16 = chk.load_f16(fx["proto"], (meta["proto_h"], meta["proto_w"], meta["n_coeff"]))
        py_dets = chk.ref_from_native(det16, proto16, meta["src_h"], meta["src_w"],
                                      (meta["new_w"], meta["new_h"], meta["pad_l"], meta["pad_t"]))
        ref_cache = {}
        h, w = int(meta["src_h"]), int(meta["src_w"])
        base_cpp = None
        for vi, name in enumerate(run_names):
            out_dir = os.path.join(args.work, name)
            os.makedirs(out_dir, exist_ok=True)
            out_path = os.path.join(out_dir, iid + ".json")
            cj = run_decode(args.cpp, fx, meta, ALL_VARIANTS[name], out_path)
            cpp_dets = cj["dets"]
            if name == "base":
                base_cpp = cpp_dets
                if "base" not in names:
                    continue
            matched, unmatched_cpp = match_dets(py_dets, cpp_dets)
            max_score = 0.0
            max_box = 0.0
            masks_compared = 0
            mask_missing = 0
            image_pixels = 0
            image_diff = 0
            image_ious = []
            space_pixels = 0
            space_diff = 0
            space_ious = []
            for pi, ci in matched:
                p = py_dets[pi]
                c = cpp_dets[ci]
                max_score = max(max_score, abs(p["score"] - c["score"]))
                max_box = max(max_box, abs(p["x1"] - c["x1"]), abs(p["y1"] - c["y1"]),
                              abs(p["x2"] - c["x2"]), abs(p["y2"] - c["y2"]))
                if pi not in ref_cache:
                    ref_cache[pi] = chk.rle_decode(p["rle"], h, w)
                ref_full = ref_cache[pi]
                mx0, my0, mw, mh, cbits = unpack_cpp_mask(c)
                space = c.get("mask_space", "image")
                if space == "image":
                    x0 = max(0, min(w, int(math.ceil(p["x1"]))))
                    y0 = max(0, min(h, int(math.ceil(p["y1"]))))
                    x1 = max(0, min(w, int(math.ceil(p["x2"]))))
                    y1 = max(0, min(h, int(math.ceil(p["y2"]))))
                    if (mx0, my0, mw, mh) == (x0, y0, x1 - x0, y1 - y0) and mw > 0 and mh > 0:
                        ref_crop = ref_full[my0:my0 + mh, mx0:mx0 + mw]
                        iou, diff, npx = iou_stats(cbits, ref_crop)
                        image_ious.append(iou)
                        image_diff += diff
                        image_pixels += npx
                        masks_compared += 1
                    else:
                        # fall back: place variant mask in full image and compare over box rect
                        if mw <= 0 or mh <= 0:
                            mask_missing += 1
                            continue
                        pred = np.zeros((h, w), dtype=bool)
                        pred[my0:my0 + mh, mx0:mx0 + mw] = cbits
                        x0 = max(0, min(w, int(math.ceil(p["x1"]))))
                        y0 = max(0, min(h, int(math.ceil(p["y1"]))))
                        x1 = max(0, min(w, int(math.ceil(p["x2"]))))
                        y1 = max(0, min(h, int(math.ceil(p["y2"]))))
                        a = pred[y0:y1, x0:x1]
                        b = ref_full[y0:y1, x0:x1]
                        iou, diff, npx = iou_stats(a, b)
                        image_ious.append(iou)
                        image_diff += diff
                        image_pixels += npx
                        masks_compared += 1
                else:
                    if mw <= 0 or mh <= 0:
                        mask_missing += 1
                        continue
                    x0 = max(0, min(w, int(math.ceil(p["x1"]))))
                    y0 = max(0, min(h, int(math.ceil(p["y1"]))))
                    x1 = max(0, min(w, int(math.ceil(p["x2"]))))
                    y1 = max(0, min(h, int(math.ceil(p["y2"]))))
                    if x1 <= x0 or y1 <= y0:
                        mask_missing += 1
                        continue
                    recon = recon_variant_to_image(c, cbits, meta, p)
                    ref_crop = ref_full[y0:y1, x0:x1]
                    iou, diff, npx = iou_stats(recon, ref_crop)
                    image_ious.append(iou)
                    image_diff += diff
                    image_pixels += npx
                    masks_compared += 1
                    ref_small = downsample_ref_to_variant(c, cbits, ref_full, meta)
                    if ref_small is not None:
                        iou2, diff2, npx2 = iou_stats(cbits, ref_small)
                        space_ious.append(iou2)
                        space_diff += diff2
                        space_pixels += npx2
            # vs base C++ reference (all detections, including Python NMS tie mismatches)
            vb_det_equal = len(cpp_dets) == len(base_cpp)
            vb_max_box = 0.0
            vb_max_score = 0.0
            vb_masks = 0
            vb_missing = 0
            vb_pixels = 0
            vb_diff = 0
            vb_ious = []
            if vb_det_equal:
                for bi in range(len(cpp_dets)):
                    c = cpp_dets[bi]
                    b = base_cpp[bi]
                    if c["cls"] != b["cls"]:
                        vb_det_equal = False
                        break
                    vb_max_box = max(vb_max_box, abs(c["x1"] - b["x1"]), abs(c["y1"] - b["y1"]),
                                     abs(c["x2"] - b["x2"]), abs(c["y2"] - b["y2"]))
                    vb_max_score = max(vb_max_score, abs(c["score"] - b["score"]))
                    mx0, my0, mw, mh, cbits = unpack_cpp_mask(c)
                    bx0, by0, bw, bh, bbits = unpack_cpp_mask(b)
                    space = c.get("mask_space", "image")
                    if space == "image":
                        if mw <= 0 or mh <= 0 or (mx0, my0, mw, mh) != (bx0, by0, bw, bh):
                            vb_missing += 1
                            continue
                        iou, diff, npx = iou_stats(cbits, bbits)
                    else:
                        if mw <= 0 or mh <= 0 or bw <= 0 or bh <= 0:
                            vb_missing += 1
                            continue
                        recon = recon_variant_to_image(c, cbits, meta, b)
                        iou, diff, npx = iou_stats(recon, bbits)
                    vb_ious.append(iou)
                    vb_diff += diff
                    vb_pixels += npx
                    vb_masks += 1
            rec = {
                "image_id": iid,
                "vs_base_det_equal": vb_det_equal,
                "vs_base_max_box_absdiff": vb_max_box,
                "vs_base_max_score_absdiff": vb_max_score,
                "vs_base_masks_compared": vb_masks,
                "vs_base_mask_missing": vb_missing,
                "vs_base_pixels": vb_pixels,
                "vs_base_pixel_diff": vb_diff,
                "vs_base_iou_mean": float(np.mean(vb_ious)) if vb_ious else None,
                "vs_base_iou_min": float(np.min(vb_ious)) if vb_ious else None,
                "src_w": w, "src_h": h,
                "py_dets": len(py_dets),
                "cpp_dets": len(cpp_dets),
                "matched": len(matched),
                "unmatched_cpp": len(unmatched_cpp),
                "max_score_absdiff": max_score,
                "max_box_absdiff": max_box,
                "masks_compared": masks_compared,
                "mask_missing": mask_missing,
                "image_pixels": image_pixels,
                "image_pixel_diff": image_diff,
                "image_pixel_diff_rate": (image_diff / image_pixels) if image_pixels else 0.0,
                "image_iou_mean": float(np.mean(image_ious)) if image_ious else None,
                "image_iou_min": float(np.min(image_ious)) if image_ious else None,
                "space_pixels": space_pixels,
                "space_pixel_diff": space_diff,
                "space_pixel_diff_rate": (space_diff / space_pixels) if space_pixels else 0.0,
                "space_iou_mean": float(np.mean(space_ious)) if space_ious else None,
                "space_iou_min": float(np.min(space_ious)) if space_ious else None,
                "decode_ms": cj.get("decode_ms", 0.0),
            }
            fixture_results[name].append(rec)
        print("fixture %d/%d %s done (%.1fs)" % (fi + 1, len(fixtures), iid, time.time() - t_start),
              flush=True)

    summary = {"cpp": args.cpp, "fixtures": len(fixtures), "variants": {}}
    for name in names:
        recs = fixture_results[name]
        agg = {
            "images": len(recs),
            "py_dets": int(sum(r["py_dets"] for r in recs)),
            "cpp_dets": int(sum(r["cpp_dets"] for r in recs)),
            "matched": int(sum(r["matched"] for r in recs)),
            "unmatched_py": int(sum(r["py_dets"] - r["matched"] for r in recs)),
            "unmatched_cpp": int(sum(r["unmatched_cpp"] for r in recs)),
            "max_score_absdiff": max([r["max_score_absdiff"] for r in recs] or [0.0]),
            "max_box_absdiff": max([r["max_box_absdiff"] for r in recs] or [0.0]),
            "masks_compared": int(sum(r["masks_compared"] for r in recs)),
            "mask_missing": int(sum(r["mask_missing"] for r in recs)),
            "image_pixels": int(sum(r["image_pixels"] for r in recs)),
            "image_pixel_diff": int(sum(r["image_pixel_diff"] for r in recs)),
            "image_iou_mean": float(np.mean([r["image_iou_mean"] for r in recs if r["image_iou_mean"] is not None])) if any(r["image_iou_mean"] is not None for r in recs) else None,
            "image_iou_min": min([r["image_iou_min"] for r in recs if r["image_iou_min"] is not None]) if any(r["image_iou_min"] is not None for r in recs) else None,
            "space_pixels": int(sum(r["space_pixels"] for r in recs)),
            "space_pixel_diff": int(sum(r["space_pixel_diff"] for r in recs)),
            "space_iou_mean": float(np.mean([r["space_iou_mean"] for r in recs if r["space_iou_mean"] is not None])) if any(r["space_iou_mean"] is not None for r in recs) else None,
            "space_iou_min": min([r["space_iou_min"] for r in recs if r["space_iou_min"] is not None]) if any(r["space_iou_min"] is not None for r in recs) else None,
            "vs_base_det_equal": all(r["vs_base_det_equal"] for r in recs),
            "vs_base_max_box_absdiff": max([r["vs_base_max_box_absdiff"] for r in recs] or [0.0]),
            "vs_base_max_score_absdiff": max([r["vs_base_max_score_absdiff"] for r in recs] or [0.0]),
            "vs_base_masks_compared": int(sum(r["vs_base_masks_compared"] for r in recs)),
            "vs_base_mask_missing": int(sum(r["vs_base_mask_missing"] for r in recs)),
            "vs_base_pixels": int(sum(r["vs_base_pixels"] for r in recs)),
            "vs_base_pixel_diff": int(sum(r["vs_base_pixel_diff"] for r in recs)),
            "vs_base_iou_mean": float(np.mean([r["vs_base_iou_mean"] for r in recs if r["vs_base_iou_mean"] is not None])) if any(r["vs_base_iou_mean"] is not None for r in recs) else None,
            "vs_base_iou_min": min([r["vs_base_iou_min"] for r in recs if r["vs_base_iou_min"] is not None]) if any(r["vs_base_iou_min"] is not None for r in recs) else None,
            "nyu": next((r for r in recs if r["image_id"] == "nyu"), None),
            "per_image": recs,
        }
        agg["image_pixel_diff_rate"] = agg["image_pixel_diff"] / agg["image_pixels"] if agg["image_pixels"] else 0.0
        agg["space_pixel_diff_rate"] = agg["space_pixel_diff"] / agg["space_pixels"] if agg["space_pixels"] else 0.0
        summary["variants"][name] = agg
    summary["elapsed_s"] = time.time() - t_start
    json.dump(summary, open(args.out, "w"), indent=2)
    # short console summary
    for name in names:
        a = summary["variants"][name]
        print("%-16s dets=%d/%d matched=%d img_iou=%.4f/%.4f diff_rate=%.6f space_iou=%s vsbase_iou=%.4f/%.4f vsbase_diff=%d" % (
            name, a["cpp_dets"], a["py_dets"], a["matched"],
            a["image_iou_mean"] if a["image_iou_mean"] is not None else -1,
            a["image_iou_min"] if a["image_iou_min"] is not None else -1,
            a["image_pixel_diff_rate"],
            ("%.4f/%.4f" % (a["space_iou_mean"], a["space_iou_min"])) if a["space_iou_mean"] is not None else "n/a",
            a["vs_base_iou_mean"] if a["vs_base_iou_mean"] is not None else -1,
            a["vs_base_iou_min"] if a["vs_base_iou_min"] is not None else -1,
            a["vs_base_pixel_diff"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
