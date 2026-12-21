// Software H.264 fallback encoder (libx264 through libavcodec).
//
// Ticket 04 fallback profile: constrained baseline, no B frames, GOP 1 s,
// Annex-B with SPS/PPS repeated on every IDR. Used by webrtc_publisher when
// the MPP path is unavailable, and by x264_encoder_bench for the CPU/latency
// numbers. The process/thread must be pinned to the A55 cluster (CPU0-3) by
// the caller (taskset -c 0-3).
#pragma once

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "nv12_pattern.hpp"

namespace webrtc_bench {

struct EncodedAccessUnit {
  std::vector<uint8_t> data;
  int64_t pts_us = 0;
  bool key = false;
  int64_t encode_us = 0;
};

struct X264EncoderConfig {
  int width = 640;
  int height = 360;
  int fps = 20;
  int bitrate_bps = 1500000;
  int gop = 20;
};

class X264H264Encoder {
 public:
  AVCodecContext* ctx = nullptr;
  AVFrame* frame = nullptr;
  AVPacket* pkt = nullptr;
  int width = 0, height = 0, fps = 0;
  bool force_idr = false;
  uint64_t frames_in = 0, packets = 0, bytes = 0, key_packets = 0;
  int64_t t_start_us = 0;
  int64_t first_packet_us = -1;

  bool open(const X264EncoderConfig& c, std::string* err) {
    width = c.width;
    height = c.height;
    fps = c.fps;
    const AVCodec* codec = avcodec_find_encoder_by_name("libx264");
    if (!codec) {
      *err = "libx264 encoder not available in this FFmpeg build";
      return false;
    }
    ctx = avcodec_alloc_context3(codec);
    if (!ctx) {
      *err = "avcodec_alloc_context3 failed";
      return false;
    }
    ctx->width = width;
    ctx->height = height;
    ctx->time_base = {1, fps};
    ctx->framerate = {fps, 1};
    ctx->pix_fmt = AV_PIX_FMT_NV12;
    ctx->bit_rate = c.bitrate_bps;
    ctx->rc_max_rate = c.bitrate_bps;
    ctx->rc_buffer_size = c.bitrate_bps / 2;
    ctx->gop_size = c.gop;
    ctx->max_b_frames = 0;
    ctx->profile = FF_PROFILE_H264_CONSTRAINED_BASELINE;
    ctx->level = 31;
    ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    // x264 ignores ctx->profile; the private option is what selects
    // constrained baseline (verified with ffprobe).
    av_opt_set(ctx->priv_data, "preset", "veryfast", 0);
    av_opt_set(ctx->priv_data, "tune", "zerolatency", 0);
    av_opt_set(ctx->priv_data, "profile", "baseline", 0);
    av_opt_set(ctx->priv_data, "x264-params",
               "repeat-headers=1:annexb=1:scenecut=0", 0);
    if (avcodec_open2(ctx, codec, nullptr) < 0) {
      *err = "avcodec_open2(libx264) failed";
      return false;
    }
    frame = av_frame_alloc();
    pkt = av_packet_alloc();
    if (!frame || !pkt) {
      *err = "av_frame_alloc/av_packet_alloc failed";
      return false;
    }
    frame->format = ctx->pix_fmt;
    frame->width = ctx->width;
    frame->height = ctx->height;
    if (av_frame_get_buffer(frame, 32) < 0) {
      *err = "av_frame_get_buffer failed";
      return false;
    }
    t_start_us = now_us();
    return true;
  }

  void requestIdr() { force_idr = true; }

  // Push one NV12 frame; packets drained immediately are queued for
  // takeAccessUnit(). Used by the publisher's paced main loop.
  void putFrame(int64_t frame_index, int64_t pts_us) {
    const int64_t put_us = now_us();
    putFrame(frame_index, pts_us,
             [&](const uint8_t* data, size_t size, int64_t au_pts, bool key) {
               EncodedAccessUnit au;
               au.data.assign(data, data + size);
               au.pts_us = au_pts;
               au.key = key;
               au.encode_us = now_us() - put_us;
               pending_.push_back(std::move(au));
             });
  }

  bool takeAccessUnit(EncodedAccessUnit* out) {
    if (pending_.empty()) return false;
    *out = std::move(pending_.front());
    pending_.pop_front();
    return true;
  }

  size_t pending() const { return pending_.size(); }

  // Push one NV12 frame and drain all packets. on_packet receives an Annex-B
  // access unit, capture pts_us, and whether it contains an IDR.
  template <typename OnPacket>
  bool putFrame(int64_t frame_index, int64_t pts_us, OnPacket on_packet,
                std::vector<double>* latencies_us = nullptr) {
    if (!ctx || !frame || !pkt) return false;
    if (av_frame_make_writable(frame) < 0) return false;
    fill(frame, static_cast<int>(frame_index));
    frame->pts = frame_index;
    // AVFrame is reused: reset pict_type or x264 keeps every frame an I frame.
    frame->pict_type = (force_idr || frame_index % fps == 0)
                           ? AV_PICTURE_TYPE_I
                           : AV_PICTURE_TYPE_NONE;
    force_idr = false;
    const int64_t put_us = now_us();
    if (avcodec_send_frame(ctx, frame) < 0) return false;
    ++frames_in;
    while (avcodec_receive_packet(ctx, pkt) == 0) {
      const int64_t now = now_us();
      if (first_packet_us < 0) first_packet_us = now - t_start_us;
      ++packets;
      bytes += pkt->size;
      const bool key = (pkt->flags & AV_PKT_FLAG_KEY) != 0;
      if (key) ++key_packets;
      if (latencies_us) latencies_us->push_back(static_cast<double>(now - put_us));
      on_packet(pkt->data, static_cast<size_t>(pkt->size), pts_us, key);
      av_packet_unref(pkt);
    }
    return true;
  }

  void close() {
    if (pkt) av_packet_free(&pkt);
    if (frame) av_frame_free(&frame);
    if (ctx) avcodec_free_context(&ctx);
  }

 private:
  std::deque<EncodedAccessUnit> pending_;

  static int64_t now_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  static void fill(AVFrame* f, int frame_index) {
    fill_scrolled_nv12(f->data[0], f->linesize[0], f->data[1],
                       f->linesize[1], f->width, f->height,
                       static_cast<uint32_t>(frame_index));
  }
};

}  // namespace webrtc_bench
