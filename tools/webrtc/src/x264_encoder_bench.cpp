// Software H.264 fallback benchmark (libx264 through libavcodec).
//
// Ticket 04 fallback budget: 640x360 or 768x432, 15-20 fps, 1.5-2 Mbps,
// GOP 1 s, constrained baseline, no B frames, threads pinned to the A55
// cluster (taskset -c 0-3) by the caller. Records startup-to-first-packet
// time (budget <= 5 s), encode latency, CPU time and actual bitrate/fps.
//
// Usage: x264_encoder_bench [--width W] [--height H] [--fps F]
//        [--bitrate BPS] [--seconds S] [--out file.h264] [--json file.json]
//        [--threads N] [--preset NAME]
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
}

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "nv12_pattern.hpp"

namespace {

using Clock = std::chrono::steady_clock;

int64_t now_us() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             Clock::now().time_since_epoch())
      .count();
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const size_t i = std::min(
      v.size() - 1, static_cast<size_t>(std::floor(p * (v.size() - 1))));
  return v[i];
}

double cpu_seconds() {
  struct rusage ru {};
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec +
         (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec) / 1e6;
}

}  // namespace

int main(int argc, char** argv) {
  const int64_t process_start_us = now_us();
  int width = 640, height = 360, fps = 20, bitrate = 1500000;
  double seconds = 10.0;
  int threads = 0;
  std::string out_path, json_path, preset = "veryfast";
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> const char* {
      return i + 1 < argc ? argv[++i] : "";
    };
    if (a == "--width") width = std::atoi(next());
    else if (a == "--height") height = std::atoi(next());
    else if (a == "--fps") fps = std::atoi(next());
    else if (a == "--bitrate") bitrate = std::atoi(next());
    else if (a == "--seconds") seconds = std::atof(next());
    else if (a == "--threads") threads = std::atoi(next());
    else if (a == "--preset") preset = next();
    else if (a == "--out") out_path = next();
    else if (a == "--json") json_path = next();
  }

  const AVCodec* codec = avcodec_find_encoder_by_name("libx264");
  if (!codec) {
    std::fprintf(stderr, "libx264 encoder not available in this FFmpeg build\n");
    return 2;
  }
  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  ctx->width = width;
  ctx->height = height;
  ctx->time_base = {1, fps};
  ctx->framerate = {fps, 1};
  ctx->pix_fmt = AV_PIX_FMT_NV12;
  ctx->bit_rate = bitrate;
  ctx->rc_max_rate = bitrate;
  ctx->rc_buffer_size = bitrate / 2;
  ctx->gop_size = fps;
  ctx->max_b_frames = 0;
  ctx->profile = FF_PROFILE_H264_CONSTRAINED_BASELINE;
  ctx->level = 31;
  ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
  if (threads > 0) ctx->thread_count = threads;
  // x264 ignores ctx->profile; the private "profile" option is what actually
  // selects constrained baseline (verified with ffprobe).
  av_opt_set(ctx->priv_data, "preset", preset.c_str(), 0);
  av_opt_set(ctx->priv_data, "tune", "zerolatency", 0);
  av_opt_set(ctx->priv_data, "profile", "baseline", 0);
  av_opt_set(ctx->priv_data, "x264-params",
             "repeat-headers=1:annexb=1:scenecut=0", 0);
  if (avcodec_open2(ctx, codec, nullptr) < 0) {
    std::fprintf(stderr, "avcodec_open2 failed\n");
    return 1;
  }

  AVFrame* frame = av_frame_alloc();
  AVPacket* pkt = av_packet_alloc();
  if (!frame || !pkt) {
    std::fprintf(stderr, "av_frame_alloc/av_packet_alloc failed\n");
    return 1;
  }
  frame->format = ctx->pix_fmt;
  frame->width = ctx->width;
  frame->height = ctx->height;
  if (av_frame_get_buffer(frame, 32) < 0) {
    std::fprintf(stderr, "av_frame_get_buffer failed\n");
    return 1;
  }

  std::ofstream out;
  if (!out_path.empty()) out.open(out_path, std::ios::binary);

  std::vector<double> latencies;
  uint64_t packets = 0, bytes = 0, key_packets = 0, frames_in = 0;
  int64_t first_packet_us = -1;
  const double cpu_start = cpu_seconds();
  const int64_t t0 = now_us();
  const int64_t total = static_cast<int64_t>(seconds * fps);

  for (int64_t i = 0; i < total; ++i) {
    const int64_t target = t0 + i * 1000000LL / fps;
    while (now_us() < target) {
      std::this_thread::sleep_for(std::chrono::microseconds(
          std::min<int64_t>(target - now_us(), 2000)));
    }
    if (av_frame_make_writable(frame) < 0) {
      std::fprintf(stderr, "av_frame_make_writable failed at %lld\n", (long long)i);
      break;
    }
    webrtc_bench::fill_scrolled_nv12(
        frame->data[0], frame->linesize[0], frame->data[1], frame->linesize[1],
        width, height, static_cast<uint32_t>(i));
    frame->pts = i;
    // AVFrame is reused: reset pict_type or x264 keeps every frame an I frame.
    frame->pict_type = (i % fps == 0) ? AV_PICTURE_TYPE_I
                                      : AV_PICTURE_TYPE_NONE;
    const int64_t put_us = now_us();
    if (avcodec_send_frame(ctx, frame) < 0) {
      std::fprintf(stderr, "send_frame failed at %lld\n", (long long)i);
      break;
    }
    ++frames_in;
    while (avcodec_receive_packet(ctx, pkt) == 0) {
      const int64_t now = now_us();
      if (first_packet_us < 0) first_packet_us = now - process_start_us;
      ++packets;
      bytes += pkt->size;
      if (pkt->flags & AV_PKT_FLAG_KEY) ++key_packets;
      latencies.push_back(static_cast<double>(now - put_us));
      if (out) out.write(reinterpret_cast<const char*>(pkt->data), pkt->size);
      av_packet_unref(pkt);
    }
  }
  avcodec_send_frame(ctx, nullptr);
  while (avcodec_receive_packet(ctx, pkt) == 0) {
    ++packets;
    bytes += pkt->size;
    if (pkt->flags & AV_PKT_FLAG_KEY) ++key_packets;
    if (out) out.write(reinterpret_cast<const char*>(pkt->data), pkt->size);
    av_packet_unref(pkt);
  }
  const double elapsed_s = (now_us() - t0) / 1e6;
  const double cpu_s = cpu_seconds() - cpu_start;
  const double cpu_percent = cpu_s / elapsed_s * 100.0;
  const double kbps = bytes * 8.0 / elapsed_s / 1000.0;
  const double fps_actual = frames_in / elapsed_s;

  std::printf(
      "x264 %dx%d@%d %dkbps threads=%d preset=%s frames=%llu pkts=%llu "
      "key=%llu elapsed=%.2fs fps=%.1f kbps=%.0f lat_p50=%.0f lat_p95=%.0f "
      "lat_max=%.0f first_pkt_us=%lld cpu_s=%.2f cpu_percent=%.1f\n",
      width, height, fps, bitrate / 1000, threads, preset.c_str(),
      static_cast<unsigned long long>(frames_in),
      static_cast<unsigned long long>(packets),
      static_cast<unsigned long long>(key_packets), elapsed_s, fps_actual,
      kbps, percentile(latencies, 0.50), percentile(latencies, 0.95),
      percentile(latencies, 1.0), static_cast<long long>(first_packet_us),
      cpu_s, cpu_percent);

  if (!json_path.empty()) {
    std::ofstream j(json_path);
    j << "{\n";
    j << "  \"encoder\": \"libx264\",\n";
    j << "  \"preset\": \"" << preset << "\",\n";
    j << "  \"threads\": " << threads << ",\n";
    j << "  \"width\": " << width << ",\n";
    j << "  \"height\": " << height << ",\n";
    j << "  \"fps_target\": " << fps << ",\n";
    j << "  \"bitrate_target_bps\": " << bitrate << ",\n";
    j << "  \"gop\": " << fps << ",\n";
    j << "  \"seconds\": " << elapsed_s << ",\n";
    j << "  \"frames_in\": " << frames_in << ",\n";
    j << "  \"packets\": " << packets << ",\n";
    j << "  \"key_packets\": " << key_packets << ",\n";
    j << "  \"bytes\": " << bytes << ",\n";
    j << "  \"fps_actual\": " << fps_actual << ",\n";
    j << "  \"kbps_actual\": " << kbps << ",\n";
    j << "  \"startup_to_first_packet_us\": " << first_packet_us << ",\n";
    j << "  \"encode_latency_us\": {\"p50\": " << percentile(latencies, 0.50)
      << ", \"p95\": " << percentile(latencies, 0.95)
      << ", \"max\": " << percentile(latencies, 1.0) << "},\n";
    j << "  \"cpu_seconds\": " << cpu_s << ",\n";
    j << "  \"cpu_percent\": " << cpu_percent << "\n";
    j << "}\n";
  }

  av_packet_free(&pkt);
  av_frame_free(&frame);
  avcodec_free_context(&ctx);
  return 0;
}
