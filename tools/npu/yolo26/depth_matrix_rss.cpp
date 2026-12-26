// depth_matrix_rss.cpp: single-context RSS delta for one RKNN depth model (zero-copy IO).
// Build: g++ -O2 -std=c++17 depth_matrix_rss.cpp -I/home/cat/.local/include \
//   -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o depth_matrix_rss
#include <rknn_api.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

static long rss_kb(const char* key) {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind(key, 0) == 0) return std::stol(line.substr(strlen(key)));
  }
  return -1;
}

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: %s model.rknn\n", argv[0]); return 2; }
  std::ifstream f(argv[1], std::ios::binary);
  if (!f) { std::fprintf(stderr, "cannot open: %s\n", argv[1]); return 2; }
  std::vector<uint8_t> model((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  long rss0 = rss_kb("VmRSS:"), hwm0 = rss_kb("VmHWM:");
  rknn_context ctx = 0;
  int ret = rknn_init(&ctx, model.data(), model.size(), 0, nullptr);
  if (ret < 0) { std::fprintf(stderr, "rknn_init failed: %d\n", ret); return 1; }
  long rss1 = rss_kb("VmRSS:");
  rknn_mem_size ms{};
  if (rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &ms, sizeof(ms)) != 0) std::memset(&ms, 0, sizeof(ms));
  rknn_tensor_attr in{}; in.index = 0;
  rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in, sizeof(in));
  rknn_tensor_attr out{}; out.index = 0;
  rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out, sizeof(out));
  uint32_t w = in.dims[1], h = in.dims[2], c = in.dims[3];
  uint32_t wstride = in.w_stride ? in.w_stride : w;
  in.type = RKNN_TENSOR_UINT8; in.fmt = RKNN_TENSOR_NHWC; in.pass_through = 0; in.h_stride = 0;
  in.size = h * wstride * c; in.size_with_stride = in.size; in.n_elems = in.size;
  rknn_tensor_mem* im = rknn_create_mem(ctx, in.size_with_stride);
  rknn_set_io_mem(ctx, im, &in);
  rknn_tensor_mem* om = rknn_create_mem(ctx, out.size_with_stride);
  rknn_set_io_mem(ctx, om, &out);
  long rss2 = rss_kb("VmRSS:");
  std::memset(im->virt_addr, 0, im->size);
  ret = rknn_run(ctx, nullptr);
  long rss3 = rss_kb("VmRSS:");
  long hwm3 = rss_kb("VmHWM:");
  std::printf("{\"model\":\"%s\",\"run_ret\":%d,\"input_dims\":[%u,%u,%u],\"input_type\":%d,\"output_type\":%d,"
              "\"model_bytes\":%zu,\"rss_before_kb\":%ld,\"rss_after_init_kb\":%ld,\"rss_after_io_kb\":%ld,"
              "\"rss_after_run_kb\":%ld,\"rss_delta_kb\":%ld,\"rss_delta_io_kb\":%ld,\"rss_delta_run_kb\":%ld,"
              "\"hwm_delta_kb\":%ld,"
              "\"mem\":{\"weight\":%u,\"internal\":%u,\"dma_allocated\":%llu},\"imgsz\":[%u,%u]}\n",
              argv[1], ret, h, w, c, (int)in.type, (int)out.type, model.size(),
              rss0, rss1, rss2, rss3, rss1 - rss0, rss2 - rss1, rss3 - rss2, hwm3 - hwm0,
              ms.total_weight_size, ms.total_internal_size, (unsigned long long)ms.total_dma_allocated_size, h, w);
  rknn_destroy_mem(ctx, im); rknn_destroy_mem(ctx, om); rknn_destroy(ctx);
  return 0;
}
