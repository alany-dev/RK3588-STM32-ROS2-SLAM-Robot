#!/usr/bin/env python3
"""Reference (NumPy) port of the metric3d 3D postprocess for parity checks.

Reads the PPFIX1 binary fixture and writes the same JSON result shape as
postprocess_bench.cpp (frames[].plane / targets / speeds). The algorithm
mirrors 参考项目/metric3d/run3d.py + score3d.py on the 1/4 grid; RNG is the
same 64-bit LCG used by the C++ benchmark so RANSAC draws are identical.

Usage: python3 postprocess_reference.py --fixture F.bin --out ref.json
"""
import argparse
import json
import math
import struct

import numpy as np

# Params mirrored in postprocess.hpp (keep in sync)
HORIZON_OFFSET = 8
RANSAC_POINTS = 600
RANSAC_ITERS = 80
TOL = 0.08
MAX_Z = 30.0
MIN_CAND = 100
MIN_INLIERS = 50
NORMAL_COS_MIN = math.cos(math.radians(25.0))
HY_MAX = 40.0
HY_DIS = 0.5
ERODE_RADIUS = 1
CUT_MARGIN = 1
WIN_S = 3.0
MIN_SAMPLES = 6
MIN_COVERAGE = 0.8
MAX_GAP_S = 0.7
R_DEPTH = {2: 0.5, 5: 0.5, 7: 0.5}
R_HYBRID = {2: 1.25, 5: 1.25, 7: 1.25}


class Lcg:
    def __init__(self, seed=0x9E3779B97F4A7C15):
        self.state = seed & 0xFFFFFFFFFFFFFFFF

    def next(self):
        self.state = (self.state * 6364136223846793005 + 1442695040888963407) & 0xFFFFFFFFFFFFFFFF
        return self.state >> 33

    def below(self, n):
        return self.next() % n


def read_fixture(path):
    frames = []
    with open(path, "rb") as fh:
        data = fh.read()
    assert data[:8] == b"PPFIX1\0\0", "bad magic"
    n_frames, W, H, _ = struct.unpack_from("<iiii", data, 8)
    off = 24
    for _ in range(n_frames):
        (t_us,) = struct.unpack_from("<q", data, off)
        off += 8
        pose = np.array(struct.unpack_from("<16d", data, off), dtype=np.float64).reshape(4, 4)
        off += 128
        (n_det,) = struct.unpack_from("<i", data, off)
        off += 4
        dets = []
        for _d in range(n_det):
            track_id, cls, conf, x0, y0, x1, y1 = struct.unpack_from("<iifffff", data, off)
            off += 28
            (n_runs,) = struct.unpack_from("<I", data, off)
            off += 4
            mask = np.zeros(W * H, dtype=np.uint8)
            pos = 0
            for _r in range(n_runs):
                n, v = struct.unpack_from("<HB", data, off)
                off += 3
                mask[pos:pos + n] = v
                pos += n
            assert pos == W * H
            dets.append({"track_id": track_id, "cls": cls, "conf": conf,
                         "box": [x0, y0, x1, y1], "mask": mask.reshape(H, W)})
        depth = np.frombuffer(data, dtype="<f4", count=W * H, offset=off).reshape(H, W).copy()
        off += W * H * 4
        frames.append({"t_us": t_us, "pose": pose, "dets": dets, "depth": depth})
    return frames


def dilate3(m):
    out = np.zeros_like(m)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            ys = slice(max(0, dy), m.shape[0] + min(0, dy))
            xs = slice(max(0, dx), m.shape[1] + min(0, dx))
            yd = slice(max(0, -dy), m.shape[0] + min(0, -dy))
            xd = slice(max(0, -dx), m.shape[1] + min(0, -dx))
            out[ys, xs] |= m[yd, xd]
    return out


def road_plane(depth, union, K, lcg):
    H, W = depth.shape
    fx, fy, cx, cy = K
    row0 = int(cy) + HORIZON_OFFSET
    ys, xs = np.nonzero(~union[row0:, :])
    ys = ys + row0
    if len(ys) < MIN_CAND:
        return None, 0
    idx = list(range(len(ys)))
    k = min(RANSAC_POINTS, len(ys))
    for i in range(k):
        j = i + lcg.below(len(ys) - i)
        idx[i], idx[j] = idx[j], idx[i]
    sel = np.array(idx[:k])
    sy, sx = ys[sel], xs[sel]
    z = depth[sy, sx]
    ok = np.isfinite(z) & (z > 0.5) & (z < MAX_Z)
    P = np.stack([(sx[ok] - cx) * z[ok] / fx, (sy[ok] - cy) * z[ok] / fy, z[ok]], 1).astype(np.float64)
    if len(P) < 100:
        return None, len(P)
    best, bn = None, 0
    for _ in range(RANSAC_ITERS):
        i0, i1, i2 = lcg.below(len(P)), lcg.below(len(P)), lcg.below(len(P))
        a, b, c = P[i0], P[i1], P[i2]
        nv = np.cross(b - a, c - a)
        nn = np.linalg.norm(nv)
        if nn < 1e-9:
            continue
        nv = nv / nn
        if abs(nv[1]) < NORMAL_COS_MIN:
            continue
        inl = np.abs(P @ nv - nv @ a) < TOL
        cnt = int(inl.sum())
        if cnt > bn:
            bn, best = cnt, inl
    if best is None or bn < MIN_INLIERS:
        return None, len(P)
    Q = P[best]
    c0 = Q.mean(0)
    cov = (Q - c0).T @ (Q - c0) / len(Q)
    w, v = np.linalg.eigh(cov)
    nv = v[:, 0]
    if nv[1] > 0:
        nv = -nv
    d0 = float(-nv @ c0)
    resid = float(np.mean(np.abs(Q @ nv + d0)))
    return {"valid": True, "n": nv.tolist(), "d0": d0, "inliers": bn,
            "inlier_ratio": bn / len(P), "residual": resid}, len(P)


def mask_surface(depth, det, K, W, H):
    fx, fy, cx, cy = K
    x0, y0, x1, y1 = det["box"]
    x0 = max(0, int(math.floor(x0)))
    y0 = max(0, int(math.floor(y0)))
    x1 = min(W - 1, int(math.floor(x1)))
    y1 = min(H - 1, int(math.floor(y1)))
    out = {"mask_px": 0, "mask_ok": False, "x_e": 0.0, "y_e": 0.0, "z_e": 0.0,
           "cut_bottom": bool(det["box"][3] >= H - 1 - CUT_MARGIN),
           "cut_left": bool(det["box"][0] <= CUT_MARGIN),
           "cut_right": bool(det["box"][2] >= W - 1 - CUT_MARGIN),
           "mask_touch": False}
    if x1 < x0 or y1 < y0:
        return out
    mask = det["mask"]
    r = ERODE_RADIUS
    offs = [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r]
    sub = mask[y0:y1 + 1, x0:x1 + 1]
    if sub.size and (sub[0, :].any() or sub[-1, :].any() or sub[:, 0].any() or sub[:, -1].any()):
        out["mask_touch"] = bool(det["box"][0] <= CUT_MARGIN or det["box"][2] >= W - 1 - CUT_MARGIN
                                 or det["box"][1] <= CUT_MARGIN or det["box"][3] >= H - 1 - CUT_MARGIN)
    zs, xp, yp = [], [], []
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            if mask[y, x] == 0:
                continue
            ok = True
            for dx, dy in offs:
                nx, ny = x + dx, y + dy
                if nx < 0 or nx >= W or ny < 0 or ny >= H or mask[ny, nx] == 0:
                    ok = False
                    break
            if not ok:
                continue
            z = float(depth[y, x])
            if not math.isfinite(z) or z <= 0.0:
                continue
            zs.append(z)
            xp.append((x - cx) * z / fx)
            yp.append((y - cy) * z / fy)
    n = len(zs)
    out["mask_px"] = n
    if n < 5:
        return out
    out["mask_ok"] = True
    out["z_e"] = float(np.median(zs))
    out["x_e"] = float(np.median(xp))
    out["y_e"] = float(np.median(yp))
    return out


def contact(plane, u, v, K):
    fx, fy, cx, cy = K
    nv = np.array(plane["n"], dtype=np.float64)
    d0 = plane["d0"]
    r = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    den = float(nv @ r)
    if den >= -1e-6:
        return None
    t = -d0 / den
    return t * r[0], t * r[2]


def postprocess(frames, W, H, K):
    lcg = Lcg()
    tracks = {}
    out_frames = []
    for fi, fr in enumerate(frames):
        depth = fr["depth"].astype(np.float64)
        dets = fr["dets"]
        union = np.zeros((H, W), dtype=bool)
        for d in dets:
            union |= d["mask"].astype(bool)
        union = dilate3(union)
        plane, np_used = road_plane(depth, union, K, lcg)
        targets = []
        speeds = {}
        for d in dets:
            ms = mask_surface(depth, d, K, W, H)
            tr = {"track_id": d["track_id"], "cls": d["cls"], "valid": False, "method": 0,
                  "r_used": 0.0, "contact_ok": False, "gx": 0.0, "gz": 0.0,
                  "center_x": 0.0, "center_z": 0.0, "wx": 0.0, "wz": 0.0,
                  "cut_bottom": ms["cut_bottom"], "cut_left": ms["cut_left"],
                  "cut_right": ms["cut_right"], "mask_px": ms["mask_px"],
                  "x_e": ms["x_e"], "y_e": ms["y_e"], "z_e": ms["z_e"]}
            if plane is not None:
                x0, y0, x1, y1 = d["box"]
                c = contact(plane, (x0 + x1) / 2.0, y1, K)
                if c is not None:
                    tr["contact_ok"] = True
                    tr["gx"], tr["gz"] = c
            use_contact = False
            if ms["mask_ok"]:
                if plane is not None and tr["contact_ok"] and not ms["cut_bottom"] \
                        and tr["gz"] <= HY_MAX and abs(tr["gz"] / ms["z_e"] - 1.0) <= HY_DIS:
                    use_contact = True
                sx, sz = (tr["gx"], tr["gz"]) if use_contact else (ms["x_e"], ms["z_e"])
                r = (R_HYBRID if use_contact else R_DEPTH).get(d["cls"], 0.0)
                dist = math.hypot(sx, sz)
                if dist > 0:
                    cx_, cz_ = sx + r * sx / dist, sz + r * sz / dist
                    tr["valid"] = True
                    tr["method"] = 2 if use_contact else 1
                    tr["r_used"] = r
                    tr["center_x"], tr["center_z"] = cx_, cz_
                    p = fr["pose"] @ np.array([cx_, ms["y_e"], cz_, 1.0])
                    tr["wx"], tr["wz"] = float(p[0]), float(p[2])
            targets.append(tr)
            if tr["valid"]:
                tracks.setdefault(d["track_id"], []).append((fr["t_us"] / 1e6, tr["wx"], tr["wz"]))
        # speeds after this frame's samples were appended
        now = fr["t_us"] / 1e6
        for tid, hist in tracks.items():
            pts = [(t, x, z) for (t, x, z) in hist if t > now - WIN_S and t <= now + 1e-9]
            if len(pts) < MIN_SAMPLES:
                continue
            ts = np.array([p[0] for p in pts])
            xs = np.array([p[1] for p in pts])
            zs = np.array([p[2] for p in pts])
            coverage = float((ts[-1] - ts[0]) / WIN_S)
            max_gap = float(np.max(np.diff(ts))) if len(ts) > 1 else 0.0
            if coverage < MIN_COVERAGE or max_gap > MAX_GAP_S:
                continue
            i, j = np.triu_indices(len(ts), 1)
            dx = (xs[j] - xs[i]) / (ts[j] - ts[i])
            dz = (zs[j] - zs[i]) / (ts[j] - ts[i])
            vx, vz = float(np.median(dx)), float(np.median(dz))
            speeds[str(tid)] = {"valid": True, "vx": vx, "vz": vz,
                                "speed_mps": float(math.hypot(vx, vz)),
                                "speed_kmh": float(math.hypot(vx, vz) * 3.6),
                                "samples": len(pts), "coverage": coverage, "max_gap_s": max_gap}
        out_frames.append({"i": fi, "t_us": fr["t_us"],
                           "plane": plane if plane else {"valid": False, "n_candidates": np_used},
                           "targets": targets, "speeds": speeds})
    return {"schema": "perception-postprocess-bench-v1", "frames": out_frames}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fixture", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    frames = read_fixture(args.fixture)
    H, W = frames[0]["depth"].shape
    # grid intrinsics fixed for the fixture (384x216, f=1200*0.25)
    K = (300.0, 300.0, 192.0, 108.0)
    res = postprocess(frames, W, H, K)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(res, fh, indent=1)
    print(f"reference wrote {len(res['frames'])} frames -> {args.out}")


if __name__ == "__main__":
    main()
