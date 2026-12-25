#!/usr/bin/env python3
"""NV12 helpers for the ticket-19 production-path gate.

RGB -> NV12 uses the BT.601 limited-range integer transform that is the
inverse of RGA's NV12 -> RGB888 path (rga_letterbox_test.cpp yuv_to_rgb):
  Y = ((66R + 129G + 25B + 128) >> 8) + 16
  U = ((-38R - 74G + 112B + 128) >> 8) + 128
  V = ((112R - 94G - 18B + 128) >> 8) + 128
Chroma is the 2x2 block average (NV12 4:2:0).
"""
import numpy as np


def rgb_to_nv12(rgb):
    """Convert an HxWx3 uint8 RGB array to a packed NV12 byte array.

    Layout: Y plane (H*W) followed by interleaved UV plane, row-major.
    """
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("rgb_to_nv12 expects HxWx3 uint8")
    h, w = rgb.shape[:2]
    if h % 2 != 0 or w % 2 != 0:
        raise ValueError("NV12 needs even height and width")
    r = rgb[..., 0].astype(np.int32)
    g = rgb[..., 1].astype(np.int32)
    b = rgb[..., 2].astype(np.int32)
    y = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16
    y = np.clip(y, 0, 255).astype(np.uint8)
    rs = r.reshape(h // 2, 2, w // 2, 2).sum(axis=(1, 3))
    gs = g.reshape(h // 2, 2, w // 2, 2).sum(axis=(1, 3))
    bs = b.reshape(h // 2, 2, w // 2, 2).sum(axis=(1, 3))
    u = ((-38 * rs - 74 * gs + 112 * bs + 512) >> 10) + 128
    v = ((112 * rs - 94 * gs - 18 * bs + 512) >> 10) + 128
    u = np.clip(u, 0, 255).astype(np.uint8)
    v = np.clip(v, 0, 255).astype(np.uint8)
    uv = np.empty((h // 2, w // 2, 2), dtype=np.uint8)
    uv[..., 0] = u
    uv[..., 1] = v
    return np.concatenate([y.reshape(-1), uv.reshape(-1)]).astype(np.uint8)


def yuv_to_rgb_scalar(y, u, v):
    """Exact RGA-style BT.601 limited-range inverse (as in rga_letterbox_test)."""
    c = int(y) - 16
    d = int(u) - 128
    e = int(v) - 128
    r = (298 * c + 409 * e + 128) >> 8
    g = (298 * c - 100 * d - 208 * e + 128) >> 8
    b = (298 * c + 516 * d + 128) >> 8
    return (min(255, max(0, r)), min(255, max(0, g)), min(255, max(0, b)))


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    for _ in range(5):
        blocks = rng.integers(0, 256, size=(4, 4, 3), dtype=np.uint8)
        rgb = blocks.repeat(2, axis=0).repeat(2, axis=1)
        nv = rgb_to_nv12(rgb)
        h, w = rgb.shape[:2]
        y = nv[: h * w].reshape(h, w)
        uv = nv[h * w :].reshape(h // 2, w // 2, 2)
        # 2x2 block constant RGB roundtrips within the codec rounding error
        out = np.zeros_like(rgb)
        for yy in range(h):
            for xx in range(w):
                u0 = int(uv[yy // 2, xx // 2, 0])
                v0 = int(uv[yy // 2, xx // 2, 1])
                out[yy, xx] = yuv_to_rgb_scalar(int(y[yy, xx]), u0, v0)
        err = np.abs(out.astype(np.int32) - rgb.astype(np.int32))
        print("roundtrip max abs err", int(err.max()), "mean", float(err.mean()))
        assert err.max() <= 12, err.max()
    print("prod_gate_nv12 self-test ok")