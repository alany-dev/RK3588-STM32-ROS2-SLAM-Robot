// Low-latency H.264 encoder benchmark on the RK3588 MPP.
//
// Drives a synthetic NV12 source at the ticket-04 baseline (1536x864@30,
// CBR 4 Mbps, constrained baseline, no B frames, GOP 30, low-delay slice
// split) and records encoder latency, actual bitrate/fps, packet framing and
// SPS facts. Output is Annex-B, suitable for H264RtpPacketizer.
//
// Usage: mpp_encoder_bench [--width W] [--height H] [--fps F]
//        [--bitrate BPS] [--seconds S] [--out file.h264] [--json file.json]
//        [--reconfig-seconds T]   (switch through the five-level ladder)
//        [--no-split]             (one packet per frame)
#include "mpp_encoder.hpp"
#include "quality_ladder.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

using namespace webrtc_bench;

namespace {

struct Phase {
  int width, height, fps, bps;
  uint64_t frames_in, aus, idr, bytes;
  double seconds;
  double fps_actual, kbps_actual;
  int64_t first_idr_delay_us;
  double lat_p50, lat_p95;
};

}  // namespace

int main(int argc, char** argv) {
  MppEncoderConfig c;
  double seconds = 10.0;
  double reconfig_seconds = 0.0;
  std::string out_path, json_path;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> const char* {
      return i + 1 < argc ? argv[++i] : "";
    };
    if (a == "--width") c.width = std::atoi(next());
    else if (a == "--height") c.height = std::atoi(next());
    else if (a == "--fps") c.fps = std::atoi(next());
    else if (a == "--bitrate") c.bitrate_bps = std::atoi(next());
    else if (a == "--seconds") seconds = std::atof(next());
    else if (a == "--reconfig-seconds") reconfig_seconds = std::atof(next());
    else if (a == "--no-split") c.low_delay_split = false;
    else if (a == "--out") out_path = next();
    else if (a == "--json") json_path = next();
  }
  c.gop = c.fps;

  MppH264Encoder enc;
  std::string err;
  if (!enc.open(c, &err)) {
    std::fprintf(stderr, "MPP open failed: %s\n", err.c_str());
    return 1;
  }
  std::ofstream out;
  if (!out_path.empty()) out.open(out_path, std::ios::binary);

  std::vector<double> latencies;
  std::vector<int> nal_types;
  std::vector<uint8_t> au;
  bool au_has_idr = false;
  int64_t au_pts = 0;
  uint64_t aus = 0;
  uint64_t idr_aus = 0;
  uint64_t dropped_puts = 0;

  auto drain = [&]() {
    while (enc.pollPacket(
        &au, &au_pts, &au_has_idr,
        [&](const std::vector<uint8_t>& data, int64_t pts, bool idr) {
          (void)data;
          (void)pts;
          ++aus;
          if (idr) ++idr_aus;
        },
        &latencies, &out, &nal_types)) {
    }
  };

  // Run one phase at the current encoder config for `dur_s` seconds.
  auto run_phase = [&](double dur_s) -> Phase {
    const uint64_t f0 = enc.frames_in, b0 = enc.bytes, a0 = aus, i0 = idr_aus;
    const size_t l0 = latencies.size();
    const int64_t p0 = now_us();
    const int64_t total = static_cast<int64_t>(dur_s * c.fps);
    int64_t n = 0;
    while (n < total) {
      const int64_t target = p0 + n * 1000000LL / c.fps;
      while (now_us() < target) {
        drain();
        const int64_t remain = target - now_us();
        if (remain > 2000)
          std::this_thread::sleep_for(std::chrono::microseconds(remain / 2));
      }
      if (n == 0 || n % c.gop == 0) enc.requestIdr();
      if (!enc.putFrame(n * 1000000LL / c.fps)) {
        ++dropped_puts;
        drain();
        continue;
      }
      ++n;
      drain();
    }
    // Drain the tail so the last access unit is counted in this phase.
    const int64_t p_end = now_us();
    for (int i = 0; i < 50; ++i) {
      drain();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    Phase p;
    p.width = c.width;
    p.height = c.height;
    p.fps = c.fps;
    p.bps = c.bitrate_bps;
    p.frames_in = enc.frames_in - f0;
    p.aus = aus - a0;
    p.idr = idr_aus - i0;
    p.bytes = enc.bytes - b0;
    // Report the paced input window, not the drain tail, so fps is not
    // diluted by the fixed 50 ms flush at the end of each phase.
    p.seconds = (p_end - p0) / 1e6;
    p.fps_actual = p.frames_in / p.seconds;
    p.kbps_actual = p.bytes * 8.0 / p.seconds / 1000.0;
    p.first_idr_delay_us = -1;
    std::vector<double> lv(latencies.begin() + l0, latencies.end());
    p.lat_p50 = percentile(lv, 0.50);
    p.lat_p95 = percentile(lv, 0.95);
    return p;
  };

  const int64_t t0 = now_us();
  std::vector<Phase> phases;
  if (reconfig_seconds > 0.0) {
    for (int i = 0; i < QualityLadder::kLevelCount; ++i) {
      const VideoParams lv = QualityLadder::level(i);
      c.width = lv.width;
      c.height = lv.height;
      c.fps = lv.fps;
      c.bitrate_bps = lv.bitrate_bps;
      c.gop = c.fps;
      int64_t switch_us = -1;
      if (i > 0) {
        switch_us = now_us();
        if (!enc.reconfigure(c, &err)) {
          std::fprintf(stderr, "MPP reconfig failed: %s\n", err.c_str());
          return 1;
        }
      }
      const size_t idr_before = enc.idr_au_times_us.size();
      Phase p = run_phase(reconfig_seconds);
      // Time from the SET_CFG request to the first IDR AU that followed it.
      if (i > 0) {
        for (size_t k = idr_before; k < enc.idr_au_times_us.size(); ++k) {
          if (enc.idr_au_times_us[k] >= switch_us) {
            p.first_idr_delay_us = enc.idr_au_times_us[k] - switch_us;
            break;
          }
        }
      }
      phases.push_back(p);
    }
  } else {
    phases.push_back(run_phase(seconds));
  }

  const double elapsed_s = (now_us() - t0) / 1e6;
  const double input_s = elapsed_s;
  enc.close();

  const Phase& last = phases.back();
  std::printf(
      "MPP %dx%d@%d %dkbps gop=%d split=%s frames_in=%llu aus=%llu idr=%llu "
      "pkts=%llu bytes=%llu elapsed=%.2fs fps=%.1f kbps=%.0f lat_p50=%.0f "
      "lat_p95=%.0f lat_max=%.0f first_pkt_us=%lld first_idr_us=%lld "
      "dropped_puts=%llu\n",
      last.width, last.height, last.fps, last.bps / 1000, last.fps,
      c.low_delay_split ? "lowdelay" : "off",
      static_cast<unsigned long long>(enc.frames_in),
      static_cast<unsigned long long>(aus),
      static_cast<unsigned long long>(idr_aus),
      static_cast<unsigned long long>(enc.packets),
      static_cast<unsigned long long>(enc.bytes), input_s,
      enc.frames_in / input_s, enc.bytes * 8.0 / input_s / 1000.0,
      percentile(latencies, 0.50), percentile(latencies, 0.95),
      percentile(latencies, 1.0), static_cast<long long>(enc.first_packet_us),
      static_cast<long long>(enc.first_idr_us),
      static_cast<unsigned long long>(dropped_puts));
  for (size_t i = 0; i < phases.size(); ++i) {
    const Phase& p = phases[i];
    std::printf(
        "phase %zu %dx%d@%d %dkbps: fps=%.1f kbps=%.0f aus=%llu idr=%llu "
        "lat_p50=%.0f lat_p95=%.0f reconfig_to_idr_us=%lld\n",
        i, p.width, p.height, p.fps, p.bps / 1000, p.fps_actual,
        p.kbps_actual, static_cast<unsigned long long>(p.aus),
        static_cast<unsigned long long>(p.idr), p.lat_p50, p.lat_p95,
        static_cast<long long>(p.first_idr_delay_us));
  }

  if (!json_path.empty()) {
    std::ofstream j(json_path);
    j << "{\n";
    j << "  \"encoder\": \"rockchip_mpp\",\n";
    j << "  \"width\": " << last.width << ",\n";
    j << "  \"height\": " << last.height << ",\n";
    j << "  \"fps_target\": " << last.fps << ",\n";
    j << "  \"bitrate_target_bps\": " << last.bps << ",\n";
    j << "  \"gop\": " << c.gop << ",\n";
    j << "  \"low_delay_split\": " << (c.low_delay_split ? "true" : "false")
      << ",\n";
    j << "  \"seconds\": " << elapsed_s << ",\n";
    j << "  \"frames_in\": " << enc.frames_in << ",\n";
    j << "  \"access_units\": " << aus << ",\n";
    j << "  \"idr_access_units\": " << idr_aus << ",\n";
    j << "  \"packets\": " << enc.packets << ",\n";
    j << "  \"bytes\": " << enc.bytes << ",\n";
    j << "  \"fps_actual\": " << enc.frames_in / input_s << ",\n";
    j << "  \"kbps_actual\": " << enc.bytes * 8.0 / input_s / 1000.0 << ",\n";
    j << "  \"encode_latency_us\": {\"p50\": " << percentile(latencies, 0.50)
      << ", \"p95\": " << percentile(latencies, 0.95)
      << ", \"max\": " << percentile(latencies, 1.0) << "},\n";
    j << "  \"first_packet_us\": " << enc.first_packet_us << ",\n";
    j << "  \"first_idr_us\": " << enc.first_idr_us << ",\n";
    j << "  \"dropped_puts\": " << dropped_puts << ",\n";
    j << "  \"phases\": [";
    for (size_t i = 0; i < phases.size(); ++i) {
      const Phase& p = phases[i];
      if (i) j << ", ";
      j << "{\"width\": " << p.width << ", \"height\": " << p.height
        << ", \"fps_target\": " << p.fps << ", \"bitrate_target_bps\": "
        << p.bps << ", \"fps_actual\": " << p.fps_actual
        << ", \"kbps_actual\": " << p.kbps_actual << ", \"frames_in\": "
        << p.frames_in << ", \"aus\": " << p.aus << ", \"idr\": " << p.idr
        << ", \"lat_p50_us\": " << p.lat_p50 << ", \"lat_p95_us\": "
        << p.lat_p95 << ", \"reconfig_to_idr_us\": " << p.first_idr_delay_us
        << "}";
    }
    j << "],\n";
    j << "  \"nal_type_histogram\": {";
    int hist[32] = {0};
    for (int t : nal_types) {
      if (t >= 0 && t < 32) ++hist[t];
    }
    bool first = true;
    for (int t = 0; t < 32; ++t) {
      if (!hist[t]) continue;
      if (!first) j << ", ";
      j << "\"" << t << "\": " << hist[t];
      first = false;
    }
    j << "}\n}\n";
  }
  return 0;
}
