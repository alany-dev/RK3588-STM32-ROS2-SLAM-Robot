#!/usr/bin/env python3
"""Minimal ctypes wrapper around librknnrt.so (2.3.x) for board-side evaluation.

Avoids rknn-toolkit-lite2's hard-coded /usr/lib/librknnrt.so lookup so a
user-local runtime can be used without sudo.
"""
import ctypes
import os

import numpy as np

LIB = os.environ.get("LIBRKNNRT_PATH", "/home/cat/.local/lib/librknnrt.so")
lib = ctypes.CDLL(LIB)

RKNN_TENSOR_FLOAT32, RKNN_TENSOR_FLOAT16, RKNN_TENSOR_INT8, RKNN_TENSOR_UINT8 = 0, 1, 2, 3
RKNN_TENSOR_NCHW, RKNN_TENSOR_NHWC = 0, 1


class rknn_input(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32),
                ("pass_through", ctypes.c_uint8), ("type", ctypes.c_int), ("fmt", ctypes.c_int)]


class rknn_output(ctypes.Structure):
    _fields_ = [("want_float", ctypes.c_uint8), ("is_prealloc", ctypes.c_uint8),
                ("index", ctypes.c_uint32), ("buf", ctypes.c_void_p), ("size", ctypes.c_uint32)]


class rknn_inout_num(ctypes.Structure):
    _fields_ = [("n_input", ctypes.c_uint32), ("n_output", ctypes.c_uint32)]


lib.rknn_init.argtypes = [ctypes.POINTER(ctypes.c_uint64), ctypes.c_void_p, ctypes.c_uint32,
                          ctypes.c_uint32, ctypes.c_void_p]
lib.rknn_init.restype = ctypes.c_int
lib.rknn_set_core_mask.argtypes = [ctypes.c_uint64, ctypes.c_int]
lib.rknn_set_core_mask.restype = ctypes.c_int
lib.rknn_query.argtypes = [ctypes.c_uint64, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
lib.rknn_query.restype = ctypes.c_int
lib.rknn_inputs_set.argtypes = [ctypes.c_uint64, ctypes.c_uint32, ctypes.POINTER(rknn_input)]
lib.rknn_inputs_set.restype = ctypes.c_int
lib.rknn_run.argtypes = [ctypes.c_uint64, ctypes.c_void_p]
lib.rknn_run.restype = ctypes.c_int
lib.rknn_outputs_get.argtypes = [ctypes.c_uint64, ctypes.c_uint32, ctypes.POINTER(rknn_output),
                                 ctypes.c_void_p]
lib.rknn_outputs_get.restype = ctypes.c_int
lib.rknn_outputs_release.argtypes = [ctypes.c_uint64, ctypes.c_uint32, ctypes.POINTER(rknn_output)]
lib.rknn_outputs_release.restype = ctypes.c_int
lib.rknn_destroy.argtypes = [ctypes.c_uint64]
lib.rknn_destroy.restype = ctypes.c_int


class RKNN:
    def __init__(self, model_path, core_mask=None):
        self.ctx = ctypes.c_uint64(0)
        data = open(model_path, "rb").read()
        self._model = ctypes.create_string_buffer(data, len(data))
        ret = lib.rknn_init(ctypes.byref(self.ctx), self._model, len(data), 0, None)
        if ret != 0:
            raise RuntimeError(f"rknn_init failed: {ret}")
        if core_mask is not None:
            ret = lib.rknn_set_core_mask(self.ctx, core_mask)
            if ret != 0:
                raise RuntimeError(f"rknn_set_core_mask failed: {ret}")
        n = rknn_inout_num()
        ret = lib.rknn_query(self.ctx, 0, ctypes.byref(n), ctypes.sizeof(n))
        if ret != 0:
            raise RuntimeError(f"query IN_OUT_NUM failed: {ret}")
        self.n_input, self.n_output = n.n_input, n.n_output

    def run(self, img_u8):
        """Run one UINT8 NHWC input; return list of float32 numpy arrays."""
        inp = rknn_input()
        inp.index = 0
        inp.buf = img_u8.ctypes.data_as(ctypes.c_void_p)
        inp.size = img_u8.nbytes
        inp.pass_through = 0
        inp.type = RKNN_TENSOR_UINT8
        inp.fmt = RKNN_TENSOR_NHWC
        ret = lib.rknn_inputs_set(self.ctx, 1, ctypes.byref(inp))
        if ret != 0:
            raise RuntimeError(f"rknn_inputs_set failed: {ret}")
        ret = lib.rknn_run(self.ctx, None)
        if ret != 0:
            raise RuntimeError(f"rknn_run failed: {ret}")
        outs = (rknn_output * self.n_output)()
        for i in range(self.n_output):
            outs[i].want_float = 1
            outs[i].index = i
        ret = lib.rknn_outputs_get(self.ctx, self.n_output, outs, None)
        if ret != 0:
            raise RuntimeError(f"rknn_outputs_get failed: {ret}")
        res = []
        for i in range(self.n_output):
            arr = np.ctypeslib.as_array(
                ctypes.cast(outs[i].buf, ctypes.POINTER(ctypes.c_float)),
                shape=(outs[i].size // 4,))
            res.append(arr.copy())
        lib.rknn_outputs_release(self.ctx, self.n_output, outs)
        return res

    def close(self):
        if self.ctx.value:
            lib.rknn_destroy(self.ctx)
            self.ctx = ctypes.c_uint64(0)
