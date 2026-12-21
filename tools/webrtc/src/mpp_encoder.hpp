// RK3588 MPP H.264 encoder (constrained baseline, low-delay slice split).
//
// Verified configuration for ticket 04: 1536x864@30 CBR 4 Mbps, GOP 1 s,
// no B frames, SPS/PPS repeated on every IDR. Split output yields several
// packets per access unit; pollPacket() reassembles them by soi/eoi and
// returns whole Annex-B access units suitable for H264RtpPacketizer.
#pragma once

#include <rockchip/mpp_buffer.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_packet.h>
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_mpi_cmd.h>
#include <rockchip/mpp_meta.h>

#include "nv12_pattern.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace webrtc_bench {

using Clock = std::chrono::steady_clock;

inline int64_t now_us() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             Clock::now().time_since_epoch())
      .count();
}

inline double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const size_t i = std::min(
      v.size() - 1, static_cast<size_t>(std::floor(p * (v.size() - 1))));
  return v[i];
}

struct MppEncoderConfig {
  int width = 1536;
  int height = 864;
  int fps = 30;
  int bitrate_bps = 4000000;
  int gop = 30;
  bool low_delay_split = true;
  int split_arg = 8192;
};

class MppH264Encoder {
 public:
  MppCtx ctx = nullptr;
  MppApi* mpi = nullptr;
  MppEncCfg cfg = nullptr;
  MppBufferGroup group = nullptr;
  int width = 0, height = 0;
  int hor_stride = 0, ver_stride = 0;
  size_t frame_bytes = 0;
  MppBuffer buf = nullptr;
  // Input buffers retired by reconfigure while frames may still reference
  // them in MPP's async pipeline. Released once the last such frame is out.
  struct RetiredBuffer {
    MppBuffer buf;
    uint64_t last_frame;
  };
  std::deque<RetiredBuffer> retired_buffers;
  std::deque<int64_t> put_time_us;
  uint64_t frames_in = 0;
  uint64_t frames_out = 0;
  uint64_t packets = 0;
  uint64_t bytes = 0;
  uint64_t key_packets = 0;
  uint64_t intra_flagged = 0;
  std::vector<int64_t> idr_au_times_us;
  bool started = false;
  int64_t t_start_us = 0;
  int64_t first_packet_us = -1;
  int64_t first_idr_us = -1;

  bool open(const MppEncoderConfig& c, std::string* err) {
    width = c.width;
    height = c.height;
    hor_stride = (width + 15) / 16 * 16;
    ver_stride = (height + 15) / 16 * 16;
    if (mpp_create(&ctx, &mpi) != MPP_OK) {
      *err = "mpp_create failed";
      return false;
    }
    // Non-blocking input before mpp_init enables async IO so packets carry
    // KEY_INPUT_FRAME meta; output timeout also non-blocking for low latency.
    MppPollType in_timeout = MPP_POLL_NON_BLOCK;
    MppPollType out_timeout = MPP_POLL_NON_BLOCK;
    mpi->control(ctx, MPP_SET_INPUT_TIMEOUT, &in_timeout);
    mpi->control(ctx, MPP_SET_OUTPUT_TIMEOUT, &out_timeout);
    if (mpp_init(ctx, MPP_CTX_ENC, MPP_VIDEO_CodingAVC) != MPP_OK) {
      *err = "mpp_init failed";
      return false;
    }
    if (mpp_enc_cfg_init(&cfg) != MPP_OK) {
      *err = "mpp_enc_cfg_init failed";
      return false;
    }
    if (mpi->control(ctx, MPP_ENC_GET_CFG, cfg) != MPP_OK) {
      *err = "MPP_ENC_GET_CFG failed";
      return false;
    }
    auto set = [&](const char* key, int value) {
      mpp_enc_cfg_set_s32(cfg, key, value);
    };
    set("prep:width", width);
    set("prep:height", height);
    set("prep:hor_stride", hor_stride);
    set("prep:ver_stride", ver_stride);
    set("prep:format", MPP_FMT_YUV420SP);
    set("rc:mode", MPP_ENC_RC_MODE_CBR);
    set("rc:bps_target", c.bitrate_bps);
    set("rc:bps_max", c.bitrate_bps * 17 / 16);
    set("rc:bps_min", c.bitrate_bps * 15 / 16);
    set("rc:fps_in_num", c.fps);
    set("rc:fps_in_denom", 1);
    set("rc:fps_out_num", c.fps);
    set("rc:fps_out_denom", 1);
    set("rc:gop", c.gop);
    set("rc:max_reenc_times", 0);
    set("rc:drop_mode", MPP_ENC_RC_DROP_FRM_DISABLED);
    set("rc:stats_time", 1);
    set("h264:profile", 66);       // Baseline
    set("h264:level", 40);         // Level 4.0
    set("h264:cabac_en", 0);
    set("h264:trans8x8", 0);
    set("h264:stream_type", 0);    // Annex-B
    set("h264:constraint_set", (1 << 16) | 3);  // force + set0/set1
    set("base:low_delay", 1);
    if (c.low_delay_split) {
      set("split:out", MPP_ENC_SPLIT_OUT_LOWDELAY);
      set("split:mode", MPP_ENC_SPLIT_BY_BYTE);
      set("split:arg", c.split_arg);
    }
    if (mpi->control(ctx, MPP_ENC_SET_CFG, cfg) != MPP_OK) {
      *err = "MPP_ENC_SET_CFG failed";
      return false;
    }
    MppEncHeaderMode header_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    if (mpi->control(ctx, MPP_ENC_SET_HEADER_MODE, &header_mode) != MPP_OK) {
      *err = "MPP_ENC_SET_HEADER_MODE failed";
      return false;
    }
    if (mpp_buffer_group_get_internal(&group, MPP_BUFFER_TYPE_DRM) != MPP_OK) {
      *err = "mpp_buffer_group_get_internal failed";
      return false;
    }
    frame_bytes = static_cast<size_t>(hor_stride) * ver_stride * 3 / 2;
    if (mpp_buffer_get(group, &buf, frame_bytes) != MPP_OK) {
      *err = "mpp_buffer_get failed";
      return false;
    }
    // Synthetic NV12: a moving diagonal luma ramp so every frame has fresh
    // content; chroma is neutral 128. One reusable input buffer is enough
    // because the encoder copies into its internal frame on put_frame.
    std::memset(mpp_buffer_get_ptr(buf), 128, frame_bytes);
    fillBuffer();
    t_start_us = now_us();
    started = true;
    return true;
  }

  // High-entropy luma so the CBR rate controller actually has to work; a
  // smooth ramp compresses far below the 4 Mbps target and proves nothing.
  void fillBuffer(uint32_t frame_index = 0) {
    if (!buf) return;
    uint8_t* p = static_cast<uint8_t*>(mpp_buffer_get_ptr(buf));
    std::memset(p, 128, frame_bytes);
    fill_scrolled_nv12(p, hor_stride, p + hor_stride * height, hor_stride,
                       width, height, frame_index);
  }

  void releaseRetiredBuffers() {
    while (!retired_buffers.empty() &&
           retired_buffers.front().last_frame <= frames_out) {
      if (retired_buffers.front().buf)
        mpp_buffer_put(retired_buffers.front().buf);
      retired_buffers.pop_front();
    }
  }

  // Reconfigure resolution/fps/bitrate in place and request an IDR. The
  // ladder sweep on the board proved SET_CFG handles all five sizes live.
  bool reconfigure(const MppEncoderConfig& c, std::string* err) {
    width = c.width;
    height = c.height;
    hor_stride = (width + 15) / 16 * 16;
    ver_stride = (height + 15) / 16 * 16;
    auto set = [&](const char* key, int value) {
      mpp_enc_cfg_set_s32(cfg, key, value);
    };
    set("prep:width", width);
    set("prep:height", height);
    set("prep:hor_stride", hor_stride);
    set("prep:ver_stride", ver_stride);
    set("rc:bps_target", c.bitrate_bps);
    set("rc:bps_max", c.bitrate_bps * 17 / 16);
    set("rc:bps_min", c.bitrate_bps * 15 / 16);
    set("rc:fps_in_num", c.fps);
    set("rc:fps_out_num", c.fps);
    set("rc:gop", c.gop);
    if (mpi->control(ctx, MPP_ENC_SET_CFG, cfg) != MPP_OK) {
      *err = "MPP_ENC_SET_CFG (reconfig) failed";
      return false;
    }
    MppEncHeaderMode header_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    mpi->control(ctx, MPP_ENC_SET_HEADER_MODE, &header_mode);
    // Resize the input buffer when the new geometry needs more bytes.
    const size_t new_bytes =
        static_cast<size_t>(hor_stride) * ver_stride * 3 / 2;
    if (new_bytes != frame_bytes) {
      MppBuffer new_buf = nullptr;
      if (mpp_buffer_get(group, &new_buf, new_bytes) != MPP_OK) {
        *err = "mpp_buffer_get (reconfig) failed";
        return false;
      }
      if (buf) retired_buffers.push_back({buf, frames_in});
      buf = new_buf;
      frame_bytes = new_bytes;
      fillBuffer();
      releaseRetiredBuffers();
    }
    requestIdr();
    return true;
  }

  void requestIdr() {
    if (ctx && mpi) mpi->control(ctx, MPP_ENC_SET_IDR_FRAME, nullptr);
  }

  // Push one NV12 frame; returns false when the input queue is full.
  // When nv12 is null the synthetic scrolled texture is generated instead.
  bool putFrame(int64_t pts_us, const uint8_t* nv12 = nullptr) {
    if (nv12) {
      std::memcpy(mpp_buffer_get_ptr(buf), nv12, frame_bytes);
    } else {
      fillBuffer(static_cast<uint32_t>(frames_in));
    }
    MppFrame f = nullptr;
    if (mpp_frame_init(&f) != MPP_OK) return false;
    mpp_frame_set_width(f, width);
    mpp_frame_set_height(f, height);
    mpp_frame_set_hor_stride(f, hor_stride);
    mpp_frame_set_ver_stride(f, ver_stride);
    mpp_frame_set_fmt(f, MPP_FMT_YUV420SP);
    mpp_frame_set_pts(f, pts_us);
    mpp_frame_set_buffer(f, buf);
    mpp_frame_set_buf_size(f, frame_bytes);
    MPP_RET ret = mpi->encode_put_frame(ctx, f);
    if (ret != MPP_OK) {
      mpp_frame_deinit(&f);
      return false;
    }
    put_time_us.push_back(now_us());
    ++frames_in;
    return true;
  }

  // Drain one packet. Returns true if a packet was produced.
  // Calls on_au(access unit bytes, pts_us, has_idr) when an access unit ends.
  template <typename OnAccessUnit>
  bool pollPacket(std::vector<uint8_t>* au, int64_t* au_pts, bool* au_has_idr,
                  OnAccessUnit on_au, std::vector<double>* latencies_us,
                  std::ofstream* out, std::vector<int>* nal_types) {
    MppPacket pkt = nullptr;
    MPP_RET ret = mpi->encode_get_packet(ctx, &pkt);
    if (ret != MPP_OK || pkt == nullptr) return false;
    // get_pos, not get_data: split packets share one buffer and carry an
    // offset; get_data would re-read the frame start for every chunk.
    void* ptr = mpp_packet_get_pos(pkt);
    size_t len = mpp_packet_get_length(pkt);
    const int64_t pts = mpp_packet_get_pts(pkt);
    ++packets;
    bytes += len;
    if (ptr && len > 0) {
      if (out) out->write(static_cast<const char*>(ptr), len);
      au->insert(au->end(), static_cast<const uint8_t*>(ptr),
                 static_cast<const uint8_t*>(ptr) + len);
    }
    // Detect IDR NALs (type 5) and collect all NAL types in the AU.
    for (size_t i = 0; i + 3 < len; ++i) {
      const uint8_t* b = static_cast<const uint8_t*>(ptr) + i;
      if (b[0] == 0 && b[1] == 0 && (b[2] == 1 || (b[2] == 0 && b[3] == 1))) {
        const size_t hdr = b[2] == 1 ? 3 : 4;
        if (i + hdr < len) {
          const int type = b[hdr] & 0x1f;
          if (nal_types) nal_types->push_back(type);
          if (type == 5) *au_has_idr = true;
        }
      }
    }
    if (first_packet_us < 0) first_packet_us = now_us() - t_start_us;
    if (*au_has_idr && first_idr_us < 0) first_idr_us = now_us() - t_start_us;
    const bool ends =
        mpp_packet_is_partition(pkt) ? mpp_packet_is_eoi(pkt) != 0 : true;
    if (ends) {
      // Async IO: the final packet of an access unit carries the input frame
      // in its meta; the encoder hands ownership back to us. Do this only on
      // the last split packet: slice packets are emitted while the hardware
      // is still reading the frame.
      MppMeta meta = mpp_packet_get_meta(pkt);
      MppFrame input_frame = nullptr;
      if (meta &&
          mpp_meta_get_frame(meta, KEY_INPUT_FRAME, &input_frame) == MPP_OK &&
          input_frame) {
        mpp_frame_deinit(&input_frame);
      }
      ++frames_out;
      releaseRetiredBuffers();
      if (au_pts) *au_pts = pts;
      if (au_has_idr && *au_has_idr) {
        ++key_packets;
        idr_au_times_us.push_back(now_us());
      }
      if (!put_time_us.empty()) {
        const int64_t put_us = put_time_us.front();
        put_time_us.pop_front();
        if (latencies_us)
          latencies_us->push_back(static_cast<double>(now_us() - put_us));
      }
      on_au(*au, pts, *au_has_idr);
      au->clear();
      *au_has_idr = false;
    }
    mpp_packet_deinit(&pkt);
    return true;
  }

  void close() {
    put_time_us.clear();
    while (!retired_buffers.empty()) {
      if (retired_buffers.front().buf)
        mpp_buffer_put(retired_buffers.front().buf);
      retired_buffers.pop_front();
    }
    if (ctx) {
      mpi->reset(ctx);
      mpp_destroy(ctx);
      ctx = nullptr;
      mpi = nullptr;
    }
    if (cfg) {
      mpp_enc_cfg_deinit(cfg);
      cfg = nullptr;
    }
    if (buf) {
      mpp_buffer_put(buf);
      buf = nullptr;
    }
    if (group) {
      mpp_buffer_group_put(group);
      group = nullptr;
    }
  }
};

}  // namespace webrtc_bench
