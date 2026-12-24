#!/usr/bin/env python3
"""Query RKNN output tensor attrs (dims/fmt/type/qnt/scale/zp) for debugging."""
import argparse
import ctypes
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rknn_ctypes as rc

MAX_DIMS = 16
MAX_NAME = 256


class TensorAttr(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("n_dims", ctypes.c_uint32),
        ("dims", ctypes.c_uint32 * MAX_DIMS),
        ("name", ctypes.c_char * MAX_NAME),
        ("n_elems", ctypes.c_uint32),
        ("size", ctypes.c_uint32),
        ("fmt", ctypes.c_int),
        ("type", ctypes.c_int),
        ("qnt_type", ctypes.c_int),
        ("fl", ctypes.c_int8),
        ("zp", ctypes.c_int32),
        ("scale", ctypes.c_float),
        ("w_stride", ctypes.c_uint32),
        ("size_with_stride", ctypes.c_uint32),
        ("pass_through", ctypes.c_uint8),
        ("h_stride", ctypes.c_uint32),
    ]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("models", nargs="+")
    args = ap.parse_args()
    for model in args.models:
        rk = rc.RKNN(model)
        print("==", model, "n_output", rk.n_output)
        for i in range(rk.n_output):
            a = TensorAttr()
            a.index = i
            ret = rc.lib.rknn_query(rk.ctx, 2, ctypes.byref(a), ctypes.sizeof(a))
            dims = [int(a.dims[k]) for k in range(a.n_dims)]
            print({"ret": ret, "i": i, "name": a.name.decode(), "dims": dims, "fmt": int(a.fmt),
                   "type": int(a.type), "qnt": int(a.qnt_type), "fl": int(a.fl),
                   "zp": int(a.zp), "scale": float(a.scale), "size": int(a.size)})
        rk.close()


if __name__ == "__main__":
    main()
