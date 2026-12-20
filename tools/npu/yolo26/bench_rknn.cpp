// RKNN 2.3.2+ benchmark harness for RK3588 (YOLO26n-seg 640 / YOLO26n-depth 768 FP16).
// Build on RK3588:
//   g++ -O2 -std=c++17 tools/npu/yolo26/bench_rknn.cpp \
//     -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o /tmp/bench_rknn
//
// Modes:
//   info   <model>
//   single --model M --imgsz N [--core auto|0|1|2] [--runs 100] [--warmup 10] [--json out]
//   pool   --seg-model S --depth-model D [--seg-cores 0,1] [--depth-cores 2,0] [--seg-ctx 2] [--depth-ctx 2]
//          [--fps 10] [--seconds 10] [--window 4] [--dup 1] [--pin-a55] [--json out]
//   mem    --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 0,1] [--depth-cores 2,0] [--dup 1] [--json out]

#include <rknn_api.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <numeric>
#include <sched.h>
#include <string>
#include <thread>
#include <vector>

namespace {

double now_ms() {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

uint64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::vector<uint8_t> read_file(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::fprintf(stderr, "cannot open: %s\n", path.c_str());
    std::exit(1);
  }
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)),
                              std::istreambuf_iterator<char>());
}

std::string read_sys(const std::string& path) {
  std::ifstream f(path);
  std::string s;
  if (f) std::getline(f, s);
  return s;
}

long read_rss_kb(const char* key) {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind(key, 0) == 0) {
      long v = 0;
      std::sscanf(line.c_str() + std::strlen(key), "%ld", &v);
      return v;
    }
  }
  return -1;
}

struct Thermal {
  double npu_c = -1;
  double max_c = -1;
  std::map<std::string, double> zones;
};

Thermal read_thermal() {
  Thermal t;
  for (int i = 0; i < 32; ++i) {
    std::string base = "/sys/class/thermal/thermal_zone" + std::to_string(i);
    std::string type = read_sys(base + "/type");
    if (type.empty()) continue;
    std::string v = read_sys(base + "/temp");
    if (v.empty()) continue;
    double c = std::atof(v.c_str()) / 1000.0;
    t.zones[type] = c;
    if (t.max_c < 0 || c > t.max_c) t.max_c = c;
    if (type == "npu-thermal") t.npu_c = c;
  }
  return t;
}

int parse_core_mask(const std::string& s) {
  if (s == "auto" || s.empty()) return RKNN_NPU_CORE_AUTO;
  int mask = 0;
  size_t pos = 0;
  while (pos <= s.size()) {
    size_t comma = s.find(',', pos);
    std::string tok = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    if (!tok.empty()) {
      int core = std::atoi(tok.c_str());
      if (core < 0 || core > 2) {
        std::fprintf(stderr, "bad core: %s\n", tok.c_str());
        std::exit(2);
      }
      mask |= (1 << core);
    }
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return mask;
}

std::vector<int> parse_cores(const std::string& s) {
  std::vector<int> out;
  size_t pos = 0;
  while (pos <= s.size()) {
    size_t comma = s.find(',', pos);
    std::string tok = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    if (!tok.empty()) {
      if (tok == "auto") out.push_back(0);
      else out.push_back(parse_core_mask(tok));
    }
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return out;
}

const char* type_name(int t) {
  switch (t) {
    case RKNN_TENSOR_FLOAT32: return "FP32";
    case RKNN_TENSOR_FLOAT16: return "FP16";
    case RKNN_TENSOR_INT8: return "INT8";
    case RKNN_TENSOR_UINT8: return "UINT8";
    case RKNN_TENSOR_INT16: return "INT16";
    case RKNN_TENSOR_UINT16: return "UINT16";
    default: return "?";
  }
}

const char* fmt_name(int f) {
  switch (f) {
    case RKNN_TENSOR_NCHW: return "NCHW";
    case RKNN_TENSOR_NHWC: return "NHWC";
    case RKNN_TENSOR_NC1HWC2: return "NC1HWC2";
    case RKNN_TENSOR_UNDEFINED: return "UNDEF";
    default: return "?";
  }
}

std::string attr_json(const rknn_tensor_attr& a) {
  std::string s = "{";
  s += "\"name\":\"" + std::string(a.name) + "\",";
  s += "\"dims\":[";
  for (uint32_t i = 0; i < a.n_dims; ++i) {
    if (i) s += ",";
    s += std::to_string(a.dims[i]);
  }
  s += "],";
  s += "\"type\":\"" + std::string(type_name(a.type)) + "\",";
  s += "\"fmt\":\"" + std::string(fmt_name(a.fmt)) + "\",";
  s += "\"size\":" + std::to_string(a.size) + ",";
  s += "\"size_with_stride\":" + std::to_string(a.size_with_stride) + ",";
  s += "\"w_stride\":" + std::to_string(a.w_stride) + ",";
  s += "\"pass_through\":" + std::to_string((int)a.pass_through);
  s += "}";
  return s;
}

void print_attr(const char* tag, const rknn_tensor_attr& a) {
  std::printf("%s idx=%u name=%s dims=[", tag, a.index, a.name);
  for (uint32_t i = 0; i < a.n_dims; ++i) std::printf("%s%u", i ? "," : "", a.dims[i]);
  std::printf("] type=%s fmt=%s size=%u sws=%u w_stride=%u pass=%u\n",
              type_name(a.type), fmt_name(a.fmt), a.size, a.size_with_stride, a.w_stride,
              (unsigned)a.pass_through);
}

struct Percentiles {
  double p50 = 0, p95 = 0, p99 = 0, max = 0, mean = 0;
  size_t n = 0;
};

Percentiles pct(std::vector<double> v) {
  Percentiles p;
  if (v.empty()) return p;
  std::sort(v.begin(), v.end());
  p.n = v.size();
  auto at = [&](double q) {
    size_t idx = (size_t)std::ceil(q * v.size()) - 1;
    if (idx >= v.size()) idx = v.size() - 1;
    return v[idx];
  };
  p.p50 = at(0.50);
  p.p95 = at(0.95);
  p.p99 = at(0.99);
  p.max = v.back();
  p.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
  return p;
}

std::string pct_json(const Percentiles& p) {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "{\"n\":%zu,\"mean\":%.3f,\"p50\":%.3f,\"p95\":%.3f,\"p99\":%.3f,\"max\":%.3f}",
                p.n, p.mean, p.p50, p.p95, p.p99, p.max);
  return buf;
}

struct Args {
  std::map<std::string, std::string> kv;
  bool has(const std::string& k) const { return kv.count(k) > 0; }
  std::string get(const std::string& k, const std::string& d = "") const {
    auto it = kv.find(k);
    return it == kv.end() ? d : it->second;
  }
  int get_int(const std::string& k, int d = 0) const {
    return has(k) ? std::atoi(kv.at(k).c_str()) : d;
  }
  double get_double(const std::string& k, double d = 0) const {
    return has(k) ? std::atof(kv.at(k).c_str()) : d;
  }
};

Args parse_args(int argc, char** argv, int start) {
  Args a;
  for (int i = start; i < argc; ++i) {
    std::string k = argv[i];
    if (k.rfind("--", 0) != 0) continue;
    k = k.substr(2);
    std::string v;
    if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) v = argv[++i];
    else v = "1";
    a.kv[k] = v;
  }
  return a;
}

// One RKNN context with zero-copy input (UINT8 NHWC) and native NHWC output mems.
struct RKEngine {
  rknn_context ctx = 0;
  rknn_input_output_num io{};
  rknn_tensor_attr in_attr{};
  std::vector<rknn_tensor_attr> out_attrs;
  rknn_tensor_mem* in_mem = nullptr;
  std::vector<rknn_tensor_mem*> out_mems;
  rknn_mem_size mem_size{};
  std::string api_version;
  std::string drv_version;
  int core_mask = RKNN_NPU_CORE_AUTO;
  bool owns_base = true;

  bool init_from_data(const std::vector<uint8_t>& model, int mask, bool zero_copy) {
    core_mask = mask;
    int ret = rknn_init(&ctx, const_cast<uint8_t*>(model.data()), model.size(), 0, nullptr);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_init failed: %d\n", ret);
      return false;
    }
    owns_base = true;
    if (!post_init(mask, zero_copy)) return false;
    return true;
  }

  bool dup_from(const RKEngine& base, int mask, bool zero_copy) {
    core_mask = mask;
    int ret = rknn_dup_context(const_cast<rknn_context*>(&base.ctx), &ctx);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_dup_context failed: %d\n", ret);
      return false;
    }
    owns_base = false;
    if (!post_init(mask, zero_copy)) return false;
    return true;
  }

  bool post_init(int mask, bool zero_copy) {
    int ret = 0;
    rknn_sdk_version ver{};
    if (rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver)) == 0) {
      api_version = ver.api_version;
      drv_version = ver.drv_version;
    }
    if (rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != 0) {
      std::fprintf(stderr, "query IN_OUT_NUM failed\n");
      return false;
    }
    if (rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &mem_size, sizeof(mem_size)) != 0) {
      std::memset(&mem_size, 0, sizeof(mem_size));
    }
    in_attr.index = 0;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in_attr, sizeof(in_attr));
    out_attrs.resize(io.n_output);
    for (uint32_t i = 0; i < io.n_output; ++i) {
      out_attrs[i].index = i;
      rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out_attrs[i], sizeof(out_attrs[i]));
    }
    ret = rknn_set_core_mask(ctx, (rknn_core_mask)mask);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_set_core_mask(%d) failed: %d\n", mask, ret);
      return false;
    }
    if (zero_copy) {
      // FP16-native input -> UINT8 NHWC with pass_through=0: RKNN runtime normalizes on NPU.
      uint32_t w = in_attr.dims[1], h = in_attr.dims[2], c = in_attr.dims[3];
      uint32_t wstride = in_attr.w_stride ? in_attr.w_stride : w;
      in_attr.type = RKNN_TENSOR_UINT8;
      in_attr.fmt = RKNN_TENSOR_NHWC;
      in_attr.pass_through = 0;
      in_attr.h_stride = 0;
      in_attr.size = h * wstride * c;
      in_attr.size_with_stride = h * wstride * c;
      in_attr.n_elems = h * wstride * c;
      in_mem = rknn_create_mem(ctx, in_attr.size_with_stride);
      if (!in_mem) {
        std::fprintf(stderr, "rknn_create_mem(input) failed\n");
        return false;
      }
      ret = rknn_set_io_mem(ctx, in_mem, &in_attr);
      if (ret < 0) {
        std::fprintf(stderr, "rknn_set_io_mem(input) failed: %d\n", ret);
        return false;
      }
      for (uint32_t i = 0; i < io.n_output; ++i) {
        rknn_tensor_mem* m = rknn_create_mem(ctx, out_attrs[i].size_with_stride);
        if (!m) {
          std::fprintf(stderr, "rknn_create_mem(out%u) failed\n", i);
          return false;
        }
        out_mems.push_back(m);
        ret = rknn_set_io_mem(ctx, m, &out_attrs[i]);
        if (ret < 0) {
          std::fprintf(stderr, "rknn_set_io_mem(out%u) failed: %d\n", i, ret);
          return false;
        }
      }
    }
    return true;
  }

  int run() { return rknn_run(ctx, nullptr); }

  void release() {
    if (in_mem) {
      rknn_destroy_mem(ctx, in_mem);
      in_mem = nullptr;
    }
    for (auto* m : out_mems) {
      if (m) rknn_destroy_mem(ctx, m);
    }
    out_mems.clear();
    if (ctx) {
      rknn_destroy(ctx);
      ctx = 0;
    }
  }
};

struct ModelPool {
  std::vector<RKEngine*> engines;
  std::vector<std::thread> threads;
  std::mutex mtx;
  std::condition_variable cv;
  std::deque<int> queue;
  bool stop = false;
  std::vector<std::vector<double>> run_ms;
  std::atomic<int> errors{0};

  void start(const std::vector<RKEngine*>& e, const std::vector<uint8_t>& fill_buf,
             bool pin_a55, std::atomic<int>* done_count, std::atomic<int>* done_total,
             std::mutex* done_mtx, std::condition_variable* done_cv,
             std::vector<double>* start_ns, int n_frames) {
    engines = e;
    run_ms.assign(engines.size(), {});
    for (size_t wi = 0; wi < engines.size(); ++wi) {
      threads.emplace_back([this, wi, &fill_buf, pin_a55, done_count, done_total, done_mtx,
                            done_cv, start_ns, n_frames]() {
        if (pin_a55) {
          cpu_set_t set;
          CPU_ZERO(&set);
          // RK3588 A55 little cores are CPUs 0-3; A76 big cores are 4-7.
          CPU_SET((int)wi % 4, &set);
          sched_setaffinity(0, sizeof(set), &set);
        }
        RKEngine* eng = engines[wi];
        while (true) {
          int frame_id = -1;
          {
            std::unique_lock<std::mutex> lk(mtx);
            cv.wait(lk, [&] { return stop || !queue.empty(); });
            if (stop && queue.empty()) return;
            frame_id = queue.front();
            queue.pop_front();
          }
          if (eng->in_mem && !fill_buf.empty()) {
            std::memcpy(eng->in_mem->virt_addr, fill_buf.data(),
                        std::min((size_t)eng->in_mem->size, fill_buf.size()));
          }
          uint64_t t0 = now_ns();
          int ret = eng->run();
          uint64_t t1 = now_ns();
          if (ret != 0) errors.fetch_add(1);
          // touch first output byte to keep the result live
          if (!eng->out_mems.empty() && eng->out_mems[0]->virt_addr) {
            volatile uint8_t v = *(volatile uint8_t*)eng->out_mems[0]->virt_addr;
            (void)v;
          }
          run_ms[wi].push_back((t1 - t0) / 1e6);
          {
            std::lock_guard<std::mutex> lk(*done_mtx);
            done_count[frame_id].fetch_add(1);
            done_total->fetch_add(1);
            if (start_ns) (*start_ns)[frame_id] = (double)t0;
            done_cv->notify_all();
          }
        }
      });
    }
  }

  void submit(int frame_id) {
    {
      std::lock_guard<std::mutex> lk(mtx);
      queue.push_back(frame_id);
    }
    cv.notify_one();
  }

  void shutdown() {
    {
      std::lock_guard<std::mutex> lk(mtx);
      stop = true;
    }
    cv.notify_all();
    for (auto& t : threads) {
      if (t.joinable()) t.join();
    }
    threads.clear();
  }

  std::vector<double> all_run_ms() const {
    std::vector<double> out;
    for (const auto& v : run_ms) out.insert(out.end(), v.begin(), v.end());
    return out;
  }
};

int mode_info(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: bench_rknn info <model.rknn>\n");
    return 2;
  }
  std::string path = argv[2];
  auto model = read_file(path);
  rknn_context ctx = 0;
  int ret = rknn_init(&ctx, model.data(), model.size(), 0, nullptr);
  if (ret < 0) {
    std::fprintf(stderr, "rknn_init failed: %d\n", ret);
    return 1;
  }
  rknn_sdk_version ver{};
  rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver));
  rknn_input_output_num io{};
  rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
  rknn_mem_size ms{};
  rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &ms, sizeof(ms));
  std::printf("model=%s size=%zu api=%s drv=%s n_input=%u n_output=%u\n", path.c_str(),
              model.size(), ver.api_version, ver.drv_version, io.n_input, io.n_output);
  for (uint32_t i = 0; i < io.n_input; ++i) {
    rknn_tensor_attr a{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &a, sizeof(a));
    print_attr("INPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &a, sizeof(a));
    print_attr("NATIVE_INPUT", a);
  }
  for (uint32_t i = 0; i < io.n_output; ++i) {
    rknn_tensor_attr a{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &a, sizeof(a));
    print_attr("OUTPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_NATIVE_OUTPUT_ATTR, &a, sizeof(a));
    print_attr("NATIVE_OUTPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    if (rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &a, sizeof(a)) == 0)
      print_attr("NATIVE_NHWC_OUTPUT", a);
  }
  std::printf("mem: weight=%u internal=%u dma_allocated=%llu sram=%u free_sram=%u\n",
              ms.total_weight_size, ms.total_internal_size,
              (unsigned long long)ms.total_dma_allocated_size, ms.total_sram_size,
              ms.free_sram_size);
  rknn_destroy(ctx);
  return 0;
}

int mode_single(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string model_path = a.get("model");
  if (model_path.empty()) {
    std::fprintf(stderr, "single requires --model\n");
    return 2;
  }
  int runs = a.get_int("runs", 100);
  int warmup = a.get_int("warmup", 10);
  int mask = parse_core_mask(a.get("core", "auto"));
  auto model = read_file(model_path);
  RKEngine eng;
  if (!eng.init_from_data(model, mask, true)) return 1;
  uint32_t w = eng.in_attr.dims[1], h = eng.in_attr.dims[2];
  std::vector<uint8_t> img((size_t)w * h * 3);
  for (size_t i = 0; i < img.size(); ++i) img[i] = (uint8_t)((i * 37 + 11) & 0xff);
  // warmup
  for (int i = 0; i < warmup; ++i) {
    std::memcpy(eng.in_mem->virt_addr, img.data(), img.size());
    int ret = eng.run();
    if (ret != 0) {
      std::fprintf(stderr, "warmup run failed: %d\n", ret);
      return 1;
    }
  }
  std::vector<double> zc;
  for (int i = 0; i < runs; ++i) {
    std::memcpy(eng.in_mem->virt_addr, img.data(), img.size());
    uint64_t t0 = now_ns();
    int ret = eng.run();
    uint64_t t1 = now_ns();
    if (ret != 0) {
      std::fprintf(stderr, "run failed: %d\n", ret);
      return 1;
    }
    zc.push_back((t1 - t0) / 1e6);
  }
  // standard API path for comparison (inputs_set + run + outputs_get want_float)
  std::vector<double> std_ms;
  std::vector<rknn_output> outs(eng.io.n_output);
  rknn_input si{};
  si.index = 0;
  si.buf = img.data();
  si.size = img.size();
  si.type = RKNN_TENSOR_UINT8;
  si.fmt = RKNN_TENSOR_NHWC;
  si.pass_through = 0;
  for (int i = 0; i < warmup; ++i) {
    rknn_inputs_set(eng.ctx, 1, &si);
    rknn_run(eng.ctx, nullptr);
    for (uint32_t j = 0; j < eng.io.n_output; ++j) {
      outs[j] = rknn_output{};
      outs[j].index = j;
      outs[j].want_float = 1;
    }
    rknn_outputs_get(eng.ctx, eng.io.n_output, outs.data(), nullptr);
    rknn_outputs_release(eng.ctx, eng.io.n_output, outs.data());
  }
  for (int i = 0; i < runs; ++i) {
    uint64_t t0 = now_ns();
    rknn_inputs_set(eng.ctx, 1, &si);
    rknn_run(eng.ctx, nullptr);
    for (uint32_t j = 0; j < eng.io.n_output; ++j) {
      outs[j] = rknn_output{};
      outs[j].index = j;
      outs[j].want_float = 1;
    }
    rknn_outputs_get(eng.ctx, eng.io.n_output, outs.data(), nullptr);
    rknn_outputs_release(eng.ctx, eng.io.n_output, outs.data());
    uint64_t t1 = now_ns();
    std_ms.push_back((t1 - t0) / 1e6);
  }
  Percentiles pz = pct(zc), ps = pct(std_ms);
  std::string json = "{";
  json += "\"mode\":\"single\",";
  json += "\"model\":\"" + model_path + "\",";
  json += "\"api_version\":\"" + eng.api_version + "\",";
  json += "\"drv_version\":\"" + eng.drv_version + "\",";
  json += "\"core_mask\":" + std::to_string(mask) + ",";
  json += "\"input_dims\":[" + std::to_string(w) + "," + std::to_string(h) + ",3],";
  json += "\"outputs\":[";
  for (size_t i = 0; i < eng.out_attrs.size(); ++i) {
    if (i) json += ",";
    json += attr_json(eng.out_attrs[i]);
  }
  json += "],";
  json += "\"mem\":{\"weight\":" + std::to_string(eng.mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(eng.mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(eng.mem_size.total_dma_allocated_size) + "},";
  json += "\"rss_kb\":" + std::to_string(read_rss_kb("VmRSS:")) + ",";
  json += "\"hwm_kb\":" + std::to_string(read_rss_kb("VmHWM:")) + ",";
  Thermal th = read_thermal();
  char tbuf[128];
  std::snprintf(tbuf, sizeof(tbuf), "\"temp_npu_c\":%.1f,\"temp_max_c\":%.1f,", th.npu_c, th.max_c);
  json += tbuf;
  json += "\"zero_copy_run_ms\":" + pct_json(pz) + ",";
  json += "\"std_api_ms\":" + pct_json(ps);
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  eng.release();
  return 0;
}

int mode_mem(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string seg_path = a.get("seg-model");
  std::string depth_path = a.get("depth-model");
  if (seg_path.empty() || depth_path.empty()) {
    std::fprintf(stderr, "mem requires --seg-model and --depth-model\n");
    return 2;
  }
  int seg_n = a.get_int("seg-ctx", 2);
  int depth_n = a.get_int("depth-ctx", 2);
  bool use_dup = a.get_int("dup", 1) != 0;
  std::vector<int> seg_cores = parse_cores(a.get("seg-cores", "0,1"));
  std::vector<int> depth_cores = parse_cores(a.get("depth-cores", "2,0"));
  auto seg_model = read_file(seg_path);
  auto depth_model = read_file(depth_path);
  long rss0 = read_rss_kb("VmRSS:");
  long hwm0 = read_rss_kb("VmHWM:");
  std::vector<RKEngine*> segs, depths;
  for (int i = 0; i < seg_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)seg_cores.size() ? seg_cores[i] : seg_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(seg_model, mask, true)
                                   : e->dup_from(*segs[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) {
        std::fprintf(stderr, "dup seg %d failed, falling back to init\n", i);
        ok = e->init_from_data(seg_model, mask, true);
      }
      if (!ok) return 1;
    }
    segs.push_back(e);
  }
  for (int i = 0; i < depth_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)depth_cores.size() ? depth_cores[i] : depth_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(depth_model, mask, true)
                                   : e->dup_from(*depths[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) {
        std::fprintf(stderr, "dup depth %d failed, falling back to init\n", i);
        ok = e->init_from_data(depth_model, mask, true);
      }
      if (!ok) return 1;
    }
    depths.push_back(e);
  }
  long rss1 = read_rss_kb("VmRSS:");
  long hwm1 = read_rss_kb("VmHWM:");
  auto sum_mem = [](const std::vector<RKEngine*>& v, bool weight) {
    uint64_t s = 0;
    for (auto* e : v) s += weight ? e->mem_size.total_weight_size : e->mem_size.total_internal_size;
    return s;
  };
  auto sum_dma = [](const std::vector<RKEngine*>& v) {
    uint64_t s = 0;
    for (auto* e : v) s += e->mem_size.total_dma_allocated_size;
    return s;
  };
  std::string json = "{";
  json += "\"mode\":\"mem\",";
  json += "\"seg_ctx\":" + std::to_string(seg_n) + ",\"depth_ctx\":" + std::to_string(depth_n) + ",";
  json += "\"dup\":" + std::to_string(use_dup ? 1 : 0) + ",";
  json += "\"seg_cores\":[";
  for (size_t i = 0; i < seg_cores.size(); ++i) json += (i ? "," : "") + std::to_string(seg_cores[i]);
  json += "],\"depth_cores\":[";
  for (size_t i = 0; i < depth_cores.size(); ++i)
    json += (i ? "," : "") + std::to_string(depth_cores[i]);
  json += "],";
  json += "\"seg_mem_per_ctx\":{\"weight\":" + std::to_string(segs[0]->mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(segs[0]->mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(segs[0]->mem_size.total_dma_allocated_size) + "},";
  json += "\"depth_mem_per_ctx\":{\"weight\":" + std::to_string(depths[0]->mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(depths[0]->mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(depths[0]->mem_size.total_dma_allocated_size) + "},";
  json += "\"seg_weight_sum\":" + std::to_string(sum_mem(segs, true)) + ",";
  json += "\"depth_weight_sum\":" + std::to_string(sum_mem(depths, true)) + ",";
  json += "\"seg_internal_sum\":" + std::to_string(sum_mem(segs, false)) + ",";
  json += "\"depth_internal_sum\":" + std::to_string(sum_mem(depths, false)) + ",";
  json += "\"seg_dma_sum\":" + std::to_string(sum_dma(segs)) + ",";
  json += "\"depth_dma_sum\":" + std::to_string(sum_dma(depths)) + ",";
  json += "\"rss_before_kb\":" + std::to_string(rss0) + ",\"rss_after_kb\":" + std::to_string(rss1) + ",";
  json += "\"hwm_before_kb\":" + std::to_string(hwm0) + ",\"hwm_after_kb\":" + std::to_string(hwm1) + ",";
  json += "\"rss_delta_kb\":" + std::to_string(rss1 - rss0) + ",";
  json += "\"hwm_delta_kb\":" + std::to_string(hwm1 - hwm0);
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  for (auto* e : segs) {
    e->release();
    delete e;
  }
  for (auto* e : depths) {
    e->release();
    delete e;
  }
  return 0;
}

int mode_pool(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string seg_path = a.get("seg-model");
  std::string depth_path = a.get("depth-model");
  if (seg_path.empty()) {
    std::fprintf(stderr, "pool requires --seg-model (and optional --depth-model)\n");
    return 2;
  }
  bool dual = !depth_path.empty();
  int seg_n = a.get_int("seg-ctx", 2);
  int depth_n = dual ? a.get_int("depth-ctx", 2) : 0;
  bool use_dup = a.get_int("dup", 1) != 0;
  double fps = a.get_double("fps", 10.0);
  double seconds = a.get_double("seconds", 10.0);
  int window = a.get_int("window", 4);
  bool pin_a55 = a.get_int("pin-a55", 0) != 0;
  std::vector<int> seg_cores = parse_cores(a.get("seg-cores", "0,1"));
  std::vector<int> depth_cores = parse_cores(a.get("depth-cores", "2,0"));
  auto seg_model = read_file(seg_path);
  std::vector<uint8_t> depth_model;
  if (dual) depth_model = read_file(depth_path);
  Thermal th0 = read_thermal();
  long rss0 = read_rss_kb("VmRSS:");
  long hwm0 = read_rss_kb("VmHWM:");

  std::vector<RKEngine*> segs, depths;
  for (int i = 0; i < seg_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)seg_cores.size() ? seg_cores[i] : seg_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(seg_model, mask, true)
                                   : e->dup_from(*segs[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) ok = e->init_from_data(seg_model, mask, true);
      if (!ok) return 1;
    }
    segs.push_back(e);
  }
  for (int i = 0; i < depth_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)depth_cores.size() ? depth_cores[i] : depth_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(depth_model, mask, true)
                                   : e->dup_from(*depths[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) ok = e->init_from_data(depth_model, mask, true);
      if (!ok) return 1;
    }
    depths.push_back(e);
  }
  // synthetic input buffers (UINT8 RGB)
  std::vector<uint8_t> seg_fill(segs[0]->in_mem->size), depth_fill;
  for (size_t i = 0; i < seg_fill.size(); ++i) seg_fill[i] = (uint8_t)((i * 31 + 7) & 0xff);
  if (dual) {
    depth_fill.resize(depths[0]->in_mem->size);
    for (size_t i = 0; i < depth_fill.size(); ++i) depth_fill[i] = (uint8_t)((i * 17 + 3) & 0xff);
  }

  int max_frames = fps > 0 ? (int)std::ceil(seconds * fps) + 64 : 200000;
  std::vector<std::atomic<int>> done_count(max_frames);
  for (auto& d : done_count) d.store(0);
  std::vector<double> start_ns(max_frames, 0.0);
  std::mutex done_mtx;
  std::condition_variable done_cv;
  std::atomic<int> done_total{0};
  int need_done = dual ? 2 : 1;
  ModelPool seg_pool, depth_pool;
  seg_pool.start(segs, seg_fill, pin_a55, done_count.data(), &done_total, &done_mtx, &done_cv,
                 &start_ns, max_frames);
  if (dual) depth_pool.start(depths, depth_fill, pin_a55, done_count.data(), &done_total,
                             &done_mtx, &done_cv, &start_ns, max_frames);

  std::vector<double> latencies;
  std::vector<double> submit_times;
  int submitted = 0, completed = 0, dropped = 0;
  uint64_t run_start = now_ns();
  double run_start_ms = now_ms();
  int next_join = 0;
  double next_submit_ms = run_start_ms;
  double end_ms = run_start_ms + seconds * 1000.0;
  // simple event loop: submit frames and join oldest completed
  std::atomic<bool> stop_sampler{false};
  std::atomic<double> temp_max{th0.max_c};
  std::atomic<double> npu_temp_max{th0.npu_c};
  std::thread sampler([&]() {
    while (!stop_sampler.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      Thermal t = read_thermal();
      if (t.max_c > temp_max.load()) temp_max.store(t.max_c);
      if (t.npu_c > npu_temp_max.load()) npu_temp_max.store(t.npu_c);
    }
  });
  while (true) {
    double now = now_ms();
    if (now >= end_ms) break;
    // submit at target fps (or as fast as possible when fps<=0)
    if (fps > 0) {
      while (now >= next_submit_ms && next_submit_ms < end_ms) {
        if (submitted - next_join < window) {
          int fid = submitted++;
          seg_pool.submit(fid);
          if (dual) depth_pool.submit(fid);
          submit_times.push_back(now);
        } else {
          dropped++;
        }
        next_submit_ms += 1000.0 / fps;
        now = now_ms();
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    } else {
      while (submitted - next_join < window) {
        int fid = submitted++;
        seg_pool.submit(fid);
        if (dual) depth_pool.submit(fid);
        submit_times.push_back(now_ms());
      }
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    // join in frame order
    while (next_join < submitted) {
      int d = done_count[next_join].load();
      if (d < need_done) break;
      uint64_t t = now_ns();
      latencies.push_back((t - (uint64_t)(submit_times[next_join] * 1e6)) / 1e6);
      next_join++;
      completed++;
    }
  }
  // drain remaining in-flight frames
  while (next_join < submitted) {
    std::unique_lock<std::mutex> lk(done_mtx);
    done_cv.wait_for(lk, std::chrono::seconds(5),
                     [&] { return done_count[next_join].load() >= need_done; });
    uint64_t t = now_ns();
    latencies.push_back((t - (uint64_t)(submit_times[next_join] * 1e6)) / 1e6);
    next_join++;
    completed++;
  }
  double elapsed_ms = now_ms() - run_start_ms;
  stop_sampler.store(true);
  sampler.join();
  seg_pool.shutdown();
  if (dual) depth_pool.shutdown();
  Thermal th1 = read_thermal();
  long rss1 = read_rss_kb("VmRSS:");
  long hwm1 = read_rss_kb("VmHWM:");
  Percentiles pl = pct(latencies);
  Percentiles ps = pct(seg_pool.all_run_ms());
  Percentiles pd = pct(depth_pool.all_run_ms());
  if (!dual) pd = Percentiles{};
  std::string json = "{";
  json += "\"mode\":\"pool\",";
  json += "\"api_version\":\"" + segs[0]->api_version + "\",";
  json += "\"drv_version\":\"" + segs[0]->drv_version + "\",";
  json += "\"seg_ctx\":" + std::to_string(seg_n) + ",\"depth_ctx\":" + std::to_string(depth_n) + ",";
  json += "\"dup\":" + std::to_string(use_dup ? 1 : 0) + ",";
  json += "\"seg_cores\":[";
  for (size_t i = 0; i < seg_cores.size(); ++i) json += (i ? "," : "") + std::to_string(seg_cores[i]);
  json += "],\"depth_cores\":[";
  for (size_t i = 0; i < depth_cores.size(); ++i)
    json += (i ? "," : "") + std::to_string(depth_cores[i]);
  json += "],";
  json += "\"fps_target\":" + std::to_string(fps) + ",";
  json += "\"seconds\":" + std::to_string(seconds) + ",";
  json += "\"window\":" + std::to_string(window) + ",";
  json += "\"submitted\":" + std::to_string(submitted) + ",";
  json += "\"completed\":" + std::to_string(completed) + ",";
  json += "\"dropped\":" + std::to_string(dropped) + ",";
  json += "\"fps_actual\":" + std::to_string(completed / (elapsed_ms / 1000.0)) + ",";
  json += "\"errors\":" + std::to_string(seg_pool.errors.load() + depth_pool.errors.load()) + ",";
  json += "\"e2e_ms\":" + pct_json(pl) + ",";
  json += "\"seg_run_ms\":" + pct_json(ps) + ",";
  json += "\"depth_run_ms\":" + pct_json(pd) + ",";
  json += "\"temp_npu_start_c\":" + std::to_string(th0.npu_c) + ",";
  json += "\"temp_npu_max_c\":" + std::to_string(npu_temp_max.load()) + ",";
  json += "\"temp_max_start_c\":" + std::to_string(th0.max_c) + ",";
  json += "\"temp_max_c\":" + std::to_string(temp_max.load()) + ",";
  json += "\"temp_npu_end_c\":" + std::to_string(th1.npu_c) + ",";
  json += "\"rss_before_kb\":" + std::to_string(rss0) + ",\"rss_after_kb\":" + std::to_string(rss1) + ",";
  json += "\"hwm_kb\":" + std::to_string(hwm1) + ",";
  json += "\"npu_freq_hz\":\"" + read_sys("/sys/class/devfreq/fdab0000.npu/cur_freq") + "\"";
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  for (auto* e : segs) {
    e->release();
    delete e;
  }
  for (auto* e : depths) {
    e->release();
    delete e;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <info|single|mem|pool> ...\n"
                 "  info   <model.rknn>\n"
                 "  single --model M [--core auto|0|1|2] [--runs 100] [--warmup 10] [--json out]\n"
                 "  mem    --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 0,1] [--depth-cores 2,0] [--dup 1] [--json out]\n"
                 "  pool   --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 0,1] [--depth-cores 2,0] [--fps 10] [--seconds 10] [--window 4] [--dup 1] [--pin-a55] [--json out]\n",
                 argv[0]);
    return 2;
  }
  std::string mode = argv[1];
  if (mode == "info") return mode_info(argc, argv);
  if (mode == "single") return mode_single(argc, argv);
  if (mode == "mem") return mode_mem(argc, argv);
  if (mode == "pool") return mode_pool(argc, argv);
  std::fprintf(stderr, "unknown mode: %s\n", mode.c_str());
  return 2;
}
