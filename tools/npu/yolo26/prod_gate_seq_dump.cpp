// Copyright 2026 alany-dev (MIT). Ticket-19 debug: replicate the production
// RknnModelExecutor letterbox prepare loop over a frame list and dump the
// 640x640 RGB input + both native outputs after every frame.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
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

void dump(const std::string & path, const void * data, size_t size)
{
  std::ofstream f(path, std::ios::binary);
  f.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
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
}  // namespace

int main(int argc, char ** argv)
{
  std::string model_path, list_path, out_dir, mode = "fill_once";
  bool sync_input = false;
  bool sync_output = false;
  bool src_dmabuf = false;
  bool no_input_dump = false;
  int core = 0;
  bool core_set = false;
  int sleep_ms = 0;
  int sleep_after_ms = 0;
  int input_sync_mode = 0;
  bool input_sync_pre = false;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--sync-input") {sync_input = true; continue;}
    if (k == "--sync-output") {sync_output = true; continue;}
    if (k == "--src-dmabuf") {src_dmabuf = true; continue;}
    if (k == "--no-input-dump") {no_input_dump = true; continue;}
    if (k == "--input-sync-pre") {input_sync_pre = true; continue;}
    if (i + 1 >= argc) {
      break;
    }
    const std::string v = argv[++i];
    if (k == "--model") {model_path = v;}
    else if (k == "--list") {list_path = v;}
    else if (k == "--out-dir") {out_dir = v;}
    else if (k == "--mode") {mode = v;}
    else if (k == "--core") {core = std::atoi(v.c_str()); core_set = true;}
    else if (k == "--sleep-ms") {sleep_ms = std::atoi(v.c_str());}
    else if (k == "--sleep-after-ms") {sleep_after_ms = std::atoi(v.c_str());}
    else if (k == "--input-sync-mode") {input_sync_mode = std::atoi(v.c_str());}
  }
  if (model_path.empty() || list_path.empty() || out_dir.empty()) {
    std::fprintf(stderr, "usage: --model M --list L --out-dir D [--mode fill_once|fill_every|imfill_every]\n");
    return 2;
  }
  struct Row {std::string name, path;};
  std::vector<Row> rows;
  {
    std::ifstream in(list_path);
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty()) {continue;}
      const size_t tab = line.find('\t');
      Row r;
      if (tab != std::string::npos) {
        r.name = line.substr(0, tab);
        r.path = line.substr(tab + 1);
      }
      if (!r.name.empty() && !r.path.empty()) {rows.push_back(r);}
    }
  }
  const auto model = read_file(model_path);
  Engine eng;
  if (!eng.init(model)) {
    std::fprintf(stderr, "engine init failed\n");
    return 1;
  }
  if (core_set) {
    const int cm_ret = rknn_set_core_mask(eng.ctx, static_cast<rknn_core_mask>(core));
    std::fprintf(stderr, "rknn_set_core_mask(%d) = %d\n", core, cm_ret);
  }
  const int src_w = 1536, src_h = 864;
  rknn_tensor_mem * src_mem = nullptr;
  if (src_dmabuf) {
    src_mem = rknn_create_mem(eng.ctx, static_cast<uint32_t>(src_w) * src_h * 3 / 2);
    if (!src_mem) {
      std::fprintf(stderr, "rknn_create_mem(src) failed\n");
      return 1;
    }
  }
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
  im_rect srect{0, 0, src_w, src_h};
  im_rect drect{pad_l, pad_t, new_w, new_h};
  im_rect prect{0, 0, 0, 0};
  im_rect full{0, 0, dst_w, dst_h};
  rga_buffer_t pat{};
  bool filled = false;
  for (size_t i = 0; i < rows.size(); ++i) {
    auto nv12 = read_file(rows[i].path);
    rga_buffer_t src;
    if (src_mem != nullptr) {
      std::memcpy(src_mem->virt_addr, nv12.data(), nv12.size());
      rknn_mem_sync(eng.ctx, src_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
      src = wrapbuffer_fd_t(src_mem->fd, src_w, src_h, src_w, src_h,
        RK_FORMAT_YCbCr_420_SP);
    } else {
      src = wrapbuffer_virtualaddr_t(nv12.data(), src_w, src_h, src_w, src_h,
        RK_FORMAT_YCbCr_420_SP);
    }
    if (mode == "imfill_every" || (mode == "imfill_once" && !filled)) {
      imfill(dst, full, 0x727272, 1);
    } else if (mode == "fill_every" || (mode == "fill_once" && !filled)) {
      std::memset(eng.in_mem->virt_addr, 114, eng.in_mem->size);
      rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
    }
    filled = true;
    if (input_sync_pre) {
      rknn_mem_sync(eng.ctx, eng.in_mem,
        static_cast<rknn_mem_sync_mode>(input_sync_mode ? input_sync_mode : 1));
    }
    const IM_STATUS st = improcess(src, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
    if (sync_input) {
      rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
    }
    if (input_sync_mode != 0) {
      rknn_mem_sync(eng.ctx, eng.in_mem,
        static_cast<rknn_mem_sync_mode>(input_sync_mode));
    }
    if (sleep_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }
    const int ret = rknn_run(eng.ctx, nullptr);
    if (sleep_after_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(sleep_after_ms));
    }
    if (st != IM_STATUS_SUCCESS || ret != 0) {
      std::fprintf(stderr, "[%zu] improcess=%d rknn_run=%d\n", i, static_cast<int>(st), ret);
      return 1;
    }
    if (sync_output) {
      for (uint32_t o = 0; o < eng.io.n_output; ++o) {
        rknn_mem_sync(eng.ctx, eng.out_mems[o], RKNN_MEMORY_SYNC_FROM_DEVICE);
      }
    }
    const std::string prefix = out_dir + "/" + std::to_string(i) + "_" + rows[i].name;
    if (!no_input_dump) {
      dump(prefix + "_input.bin", eng.in_mem->virt_addr, eng.in_mem->size);
    }
    for (uint32_t o = 0; o < eng.io.n_output; ++o) {
      dump(prefix + "_out" + std::to_string(o) + ".bin", eng.out_mems[o]->virt_addr,
        eng.out_attrs[o].size_with_stride);
    }
    std::fprintf(stderr, "[%zu/%zu] %s done\n", i + 1, rows.size(), rows[i].name.c_str());
  }
  return 0;
}