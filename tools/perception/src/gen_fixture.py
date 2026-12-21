#!/usr/bin/env python3
"""Generate a deterministic synthetic perception fixture for ticket 05.

Scene: 384x216 grid (1/4 of the 1536x864 EIS-cropped frame, f=1200 px ->
fx=fy=300, cx=192, cy=108), metric depth with a flat ground plane at camera
height 0.8 m, 8 targets (cars/persons/cyclist) with known world positions and
velocities, camera translating slowly (ego motion), 10 Hz frames over 4.5 s.
The binary layout is read by postprocess_bench.cpp and
postprocess_reference.py so both implementations consume identical bytes.

Usage:
  python3 gen_fixture.py --out /tmp/perception_fixture.bin --truth /tmp/fixture_truth.json
"""
import argparse
import json
import struct

import numpy as np

FULL_W, FULL_H = 1536, 864
SCALE = 0.25
W, H = int(FULL_W * SCALE), int(FULL_H * SCALE)  # 384, 216
FX = FY = 1200.0 * SCALE  # 300
CX, CY = 768.0 * SCALE, 432.0 * SCALE  # 192, 108
CAM_H = 0.8
MAX_Z = 30.0
HORIZON_OFFSET = 8  # 30 full-res px * 1/4
EROSION_RADIUS = 1  # grid px; reference e=2 at 1242x375 full res
FPS = 10.0
N_FRAMES = 45
EGO_VX, EGO_VZ = 0.1, 0.5  # m/s, pure translation

# id, class (COCO), size (w, h, len), x0, z0, vx, vz
TARGETS = [
    {"id": 1, "cls": 2, "size": (1.8, 1.5, 2.5), "x0": 1.2, "z0": 12.0, "vx": 0.0, "vz": 0.0},
    {"id": 2, "cls": 2, "size": (1.8, 1.5, 2.5), "x0": -2.5, "z0": 24.0, "vx": 0.0, "vz": 0.0},
    {"id": 3, "cls": 2, "size": (1.8, 1.5, 2.5), "x0": 0.2, "z0": 9.0, "vx": 0.0, "vz": 4.0},
    {"id": 4, "cls": 2, "size": (1.8, 1.5, 2.5), "x0": -0.6, "z0": 30.0, "vx": 0.0, "vz": -2.0},
    {"id": 5, "cls": 0, "size": (0.5, 1.7, 0.4), "x0": -1.0, "z0": 8.0, "vx": 0.0, "vz": 0.0},
    {"id": 6, "cls": 0, "size": (0.5, 1.7, 0.4), "x0": 1.0, "z0": 17.0, "vx": 0.0, "vz": 0.0},
    {"id": 7, "cls": 0, "size": (0.5, 1.7, 0.4), "x0": -2.4, "z0": 11.0, "vx": 1.2, "vz": 0.0},
    {"id": 8, "cls": 1, "size": (0.6, 1.6, 1.7), "x0": 0.8, "z0": 16.0, "vx": 0.0, "vz": 3.0},
]


def ray_slab(tmin, tmax, d, lo, hi):
    zero = np.abs(d) < 1e-12
    safe = np.where(zero, 1.0, d)
    t1 = np.where(zero, -np.inf if lo <= 0.0 else np.inf, lo / safe)
    t2 = np.where(zero, np.inf if hi >= 0.0 else -np.inf, hi / safe)
    return np.maximum(tmin, np.minimum(t1, t2)), np.minimum(tmax, np.maximum(t1, t2))


def rle_encode(flat):
    flat = flat.astype(np.uint8).reshape(-1)
    if flat.size == 0:
        return []
    change = np.nonzero(np.diff(flat) != 0)[0] + 1
    starts = np.concatenate(([0], change))
    ends = np.concatenate((change, [flat.size]))
    runs = []
    for s, e in zip(starts, ends):
        length = int(e - s)
        val = int(flat[s])
        while length > 0:
            n = min(length, 65535)
            runs.append((n, val))
            length -= n
    return runs


def render_frame(t, frame_idx, rng):
    xs = np.arange(W, dtype=np.float32)
    ys = np.arange(H, dtype=np.float32)
    xg, yg = np.meshgrid(xs, ys)
    rxd = (xg - CX) / FX
    ryd = (yg - CY) / FY
    # ground plane y = CAM_H in camera frame (camera y down)
    zg = np.zeros((H, W), dtype=np.float32)
    below = ryd > 1e-6
    zg[below] = CAM_H / ryd[below]
    valid = below & (zg > 0.5) & (zg < MAX_Z)
    zg[~valid] = 0.0
    zg = zg * (1.0 + rng.normal(0.0, 0.015, size=(H, W))).astype(np.float32)
    idx = rng.random((H, W))
    zg[idx < 0.01] = 0.0
    outl = (idx >= 0.01) & (idx < 0.03) & below
    zg[outl] = rng.uniform(1.0, 40.0, size=int(outl.sum())).astype(np.float32)

    ego_x, ego_z = EGO_VX * t, EGO_VZ * t
    hits = []
    dets = []
    truth_targets = []
    for tg in TARGETS:
        w, h, l = tg["size"]
        wx = tg["x0"] + tg["vx"] * t
        wz = tg["z0"] + tg["vz"] * t
        truth_targets.append({"id": tg["id"], "cls": tg["cls"], "wx": wx, "wz": wz,
                              "vx": tg["vx"], "vz": tg["vz"]})
        # world-axis-aligned box, camera pose is pure translation
        xmin, xmax = wx - w / 2 - ego_x, wx + w / 2 - ego_x
        ymin, ymax = CAM_H - h, CAM_H
        zmin, zmax = wz - l / 2 - ego_z, wz + l / 2 - ego_z
        if zmax <= 0.5:
            continue
        corners = np.array([[x, y, z] for x in (xmin, xmax) for y in (ymin, ymax)
                            for z in (zmin, zmax)], dtype=np.float64)
        zc = np.maximum(corners[:, 2], 1e-6)
        uc = CX + FX * corners[:, 0] / zc
        vc = CY + FY * corners[:, 1] / zc
        x0 = max(0, int(np.floor(uc.min())))
        x1 = min(W - 1, int(np.ceil(uc.max())))
        y0 = max(0, int(np.floor(vc.min())))
        y1 = min(H - 1, int(np.ceil(vc.max())))
        if x1 <= x0 or y1 <= y0:
            continue
        sx = xg[y0:y1 + 1, x0:x1 + 1]
        sy = yg[y0:y1 + 1, x0:x1 + 1]
        drx = (sx - CX) / FX
        dry = (sy - CY) / FY
        tmin = np.full(drx.shape, -np.inf, dtype=np.float32)
        tmax = np.full(drx.shape, np.inf, dtype=np.float32)
        tmin, tmax = ray_slab(tmin, tmax, drx, xmin, xmax)
        tmin, tmax = ray_slab(tmin, tmax, dry, ymin, ymax)
        tmin, tmax = ray_slab(tmin, tmax, np.ones_like(drx), zmin, zmax)
        hit = (tmin > 0.1) & (tmax > tmin)
        zroi = zg[y0:y1 + 1, x0:x1 + 1]
        hit &= (zroi <= 0.0) | (tmin < zroi)
        if not hit.any():
            continue
        dets.append({"id": tg["id"], "cls": tg["cls"], "conf": 0.92,
                     "bbox": [x0, y0, x1, y1], "bbox_hit": (x0, y0, x1, y1, hit, tmin)})
        hits.append((tg["id"], x0, y0, x1, y1, hit, tmin))

    masks = {tg["id"]: np.zeros((H, W), dtype=np.uint8) for tg in TARGETS}
    depth = zg.copy()
    best_z = np.full((H, W), np.inf, dtype=np.float32)
    best_id = np.full((H, W), -1, dtype=np.int32)
    for tid, x0, y0, x1, y1, hit, tmin in hits:
        zroi = best_z[y0:y1 + 1, x0:x1 + 1]
        upd = hit & (tmin < zroi)
        if upd.any():
            zroi[upd] = tmin[upd]
            best_id[y0:y1 + 1, x0:x1 + 1][upd] = tid
    for tg in TARGETS:
        tid = tg["id"]
        m = best_id == tid
        if m.any():
            masks[tid] = m.astype(np.uint8)
    obj = np.isfinite(best_z) & (best_z < 1e6)
    depth[obj] = (best_z[obj] * (1.0 + rng.normal(0.0, 0.015, size=int(obj.sum())))).astype(np.float32)

    out_dets = []
    for d in dets:
        x0, y0, x1, y1 = d["bbox"]
        out_dets.append({
            "track_id": d["id"], "cls": d["cls"], "conf": d["conf"],
            "box": [float(x0), float(y0), float(x1), float(y1)],
            "mask": masks[d["id"]],
        })
    pose = np.eye(4, dtype=np.float64)
    pose[0, 3], pose[2, 3] = ego_x, ego_z
    return {
        "t_us": int(round(t * 1e6)),
        "pose": pose.reshape(-1),
        "depth": depth.astype(np.float32),
        "dets": out_dets,
        "truth": truth_targets,
    }


def write_fixture(path, frames):
    with open(path, "wb") as fh:
        fh.write(b"PPFIX1\0\0")
        fh.write(struct.pack("<iiii", len(frames), W, H, 0))
        for fr in frames:
            fh.write(struct.pack("<q", fr["t_us"]))
            fh.write(struct.pack("<16d", *fr["pose"]))
            dets = fr["dets"]
            fh.write(struct.pack("<i", len(dets)))
            for d in dets:
                fh.write(struct.pack("<iifffff", d["track_id"], d["cls"], d["conf"],
                                     d["box"][0], d["box"][1], d["box"][2], d["box"][3]))
                runs = rle_encode(d["mask"])
                fh.write(struct.pack("<I", len(runs)))
                for n, v in runs:
                    fh.write(struct.pack("<HB", n, v))
            fh.write(fr["depth"].astype("<f4").tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--truth", required=True)
    ap.add_argument("--frames", type=int, default=N_FRAMES)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    frames = []
    truth_frames = []
    for i in range(args.frames):
        t = i / FPS
        fr = render_frame(t, i, rng)
        frames.append(fr)
        truth_frames.append({"i": i, "t": t, "targets": fr["truth"]})
    write_fixture(args.out, frames)
    truth = {
        "schema": "perception-fixture-truth-v1",
        "grid": [W, H], "fx": FX, "fy": FY, "cx": CX, "cy": CY,
        "cam_h": CAM_H, "fps": FPS, "frames": args.frames, "seed": args.seed,
        "ego": {"vx": EGO_VX, "vz": EGO_VZ},
        "targets": [{k: v for k, v in tg.items()} for tg in TARGETS],
        "truth_frames": truth_frames,
    }
    with open(args.truth, "w", encoding="utf-8") as fh:
        json.dump(truth, fh, indent=1)
    print(f"wrote {args.frames} frames -> {args.out} ({args.frames * (W * H * 5)} raw bytes)")


if __name__ == "__main__":
    main()
