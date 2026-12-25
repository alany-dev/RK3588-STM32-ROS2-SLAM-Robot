// Copyright 2026 alany-dev (MIT). Ticket-19 debug: which border-fill/sync call
// makes the RGA NV12->RGB888 zero-copy input visible to the RKNN NPU?
//
// Runs one model inference on one NV12 frame with a selectable fill/sync
// sequence and dumps the 640x640 RGB input buffer plus both native outputs.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include <rknn_api.h>
#include <rga/im2d.h>

namespace
{
std::vector<uint8_t> read_file(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::fprintf(stderr, "cannot open: %s\n", path.c_str());
    std::exit(1);
  }
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)),
                              std::istreambuf_iterator<char>());
}

struct Engine
{
  rknn_context ctx = 0;
  rknn_input_output_num io{};
  rknn_tensor_attr in_attr{};
  std::vector<rknn_tensor_attr> out_attrs;
  std::vector<rknn_tensor_mem *> out_mems;
  rknn_tensor_mem * in_mem = nullptr;

  bool init(const std::vector<uint8_t> & model)
  {
    if (rknn_init(&ctx, const_cast<uint8_t *>(model.data()), model.size(), 0, nullptr) != 0) {
      return false;
    }
    if (rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != 0) {
      return false;
    }
    in_attr.index = 0;
    if (rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in_attr, sizeof(in_attr)) != 0) {
      return false;
    }
    out_attrs.resize(io.n_output);
    for (uint32_t i = 0; i < io.n_output; ++i) {
      out_attrs[i].index = i;
      if (rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out_attrs[i],
          sizeof(out_attrs[i])) != 0) {
        return false;
      }
    }
    const uint32_t w = in_attr.dims[1];
    const uint32_t h = in_attr.dims[2];
    const uint32_t c = in_attr.dims[3];
    const uint32_t wstride = in_attr.w_stride ? in_attr.w_stride : w;
    in_attr.type = RKNN_TENSOR_UINT8;
    in_attr.fmt = RKNN_TENSOR_NHWC;
    in_attr.pass_through = 0;
    in_attr.h_stride = 0;
    in_attr.size = h * wstride * c;
    in_attr.size_with_stride = h * wstride * c;
    in_attr.n_elems = h * wstride * c;
    in_mem = rknn_create_mem(ctx, in_attr.size_with_stride);
    if (!in_mem) {
      return false;
    }
    if (rknn_set_io_mem(ctx, in_mem, &in_attr) != 0) {
      return false;
    }
    for (uint32_t i = 0; i < io.n_output; ++i) {
      rknn_tensor_mem * m = rknn_create_mem(ctx, out_attrs[i].size_with_stride);
      if (!m) {
        return false;
      }
      out_mems.push_back(m);
      if (rknn_set_io_mem(ctx, m, &out_attrs[i]) != 0) {
        return false;
      }
    }
    return true;
  }
};

void dump(const std::string & path, const void * data, size_t size)
{
  std::ofstream f(path, std::ios::binary);
  f.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string model_path, nv12_path, mode, out_dir;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (i + 1 >= argc) {
      break;
    }
    const std::string v = argv[++i];
    if (k == "--model") {model_path = v;}
    else if (k == "--nv12") {nv12_path = v;}
    else if (k == "--mode") {mode = v;}
    else if (k == "--out-dir") {out_dir = v;}
  }
  if (model_path.empty() || nv12_path.empty() || mode.empty() || out_dir.empty()) {
    std::fprintf(stderr, "usage: --model M --nv12 N --mode MODE --out-dir D\n");
    return 2;
  }
  const auto model = read_file(model_path);
  auto nv12 = read_file(nv12_path);
  Engine eng;
  if (!eng.init(model)) {
    std::fprintf(stderr, "engine init failed\n");
    return 1;
  }
  const int src_w = 1536, src_h = 864;
  const int dst_w = static_cast<int>(eng.in_attr.dims[1]);
  const int dst_h = static_cast<int>(eng.in_attr.dims[2]);
  const int w_stride = eng.in_attr.w_stride ? static_cast<int>(eng.in_attr.w_stride) : dst_w;
  const double scale = std::min(static_cast<double>(dst_w) / src_w,
                                static_cast<double>(dst_h) / src_h);
  const int new_w = static_cast<int>(std::lround(src_w * scale));
  const int new_h = static_cast<int>(std::lround(src_h * scale));
  const int pad_l = (dst_w - new_w) / 2;
  const int pad_t = (dst_h - new_h) / 2;
  rga_buffer_t dst = wrapbuffer_fd_t(eng.in_mem->fd, dst_w, dst_h, w_stride, dst_h,
    RK_FORMAT_RGB_888);
  rga_buffer_t src = wrapbuffer_virtualaddr_t(nv12.data(), src_w, src_h, src_w, src_h,
    RK_FORMAT_YCbCr_420_SP);
  im_rect srect{0, 0, src_w, src_h};
  im_rect drect{pad_l, pad_t, new_w, new_h};
  im_rect prect{0, 0, 0, 0};
  im_rect full{0, 0, dst_w, dst_h};
  rga_buffer_t pat{};
  bool sync_before = false;
  bool sync_after = false;
  bool use_imfill = false;
  bool memset_after_imfill = false;
  if (mode == "imfill") {use_imfill = true;}
  else if (mode == "imfill_sync") {use_imfill = true; sync_before = true;}
  else if (mode == "imfill_post") {use_imfill = true; sync_after = true;}
  else if (mode == "memset") {}
  else if (mode == "memset_sync") {sync_before = true;}
  else if (mode == "memset_sync_post") {sync_before = true; sync_after = true;}
  else if (mode == "memset_post") {sync_after = true;}
  else if (mode == "memset_then_imfill") {memset_after_imfill = true; use_imfill = true;}
  else {
    std::fprintf(stderr, "unknown mode %s\n", mode.c_str());
    return 2;
  }
  if (use_imfill) {
    imfill(dst, full, 0x727272, 1);
    if (memset_after_imfill) {
      std::memset(eng.in_mem->virt_addr, 114, eng.in_mem->size);
    }
  } else {
    std::memset(eng.in_mem->virt_addr, 114, eng.in_mem->size);
  }
  if (sync_before) {
    rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
  }
  const IM_STATUS st = improcess(src, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
  if (sync_after) {
    rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
  }
  const int ret = rknn_run(eng.ctx, nullptr);
  if (st != IM_STATUS_SUCCESS || ret != 0) {
    std::fprintf(stderr, "improcess=%d (%s) rknn_run=%d\n", static_cast<int>(st),
      imStrError_t(st), ret);
    return 1;
  }
  rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_FROM_DEVICE);
  dump(out_dir + "/input_rgb.bin", eng.in_mem->virt_addr, eng.in_mem->size);
  for (uint32_t i = 0; i < eng.io.n_output; ++i) {
    dump(out_dir + "/out" + std::to_string(i) + ".bin", eng.out_mems[i]->virt_addr,
      eng.out_attrs[i].size_with_stride);
  }
  std::printf("{\"mode\":\"%s\",\"improcess\":%d,\"rknn_run\":%d,\"input_bytes\":%zu,"
    "\"out0_bytes\":%u,\"out1_bytes\":%u}\n", mode.c_str(), static_cast<int>(st), ret,
    static_cast<size_t>(eng.in_mem->size), eng.out_attrs[0].size_with_stride,
    eng.out_attrs[1].size_with_stride);
  return 0;
}