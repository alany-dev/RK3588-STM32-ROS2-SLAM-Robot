// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_webrtc/features.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"

#if ROBOT_WEBRTC_HAVE_MPP
#include <rockchip/mpp_buffer.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_meta.h>
#include <rockchip/mpp_packet.h>
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_mpi_cmd.h>
#endif

namespace robot_webrtc::av
{
#if ROBOT_WEBRTC_HAVE_MPP
namespace
{
bool validate_config(const VideoEncoderConfig & config, std::string & error)
{
  if (config.fps < 1 || config.fps > 120) {
    error = "fps outside [1, 120]";
    return false;
  }
  if (config.bitrate_bps < 100'000 || config.bitrate_bps > 100'000'000) {
    error = "bitrate outside [100000, 100000000]";
    return false;
  }
  if (config.gop_frames < 0 || config.gop_frames > 3600) {
    error = "gop_frames outside [0, 3600]";
    return false;
  }
  if (config.level < 1 || config.level > 62) {
    error = "h264 level outside [1, 62]";
    return false;
  }
  if (config.split_arg < 128 || config.split_arg > 1'048'576) {
    error = "split_arg outside [128, 1048576]";
    return false;
  }
  if (config.max_in_flight == 0 || config.max_in_flight > 16) {
    error = "max_in_flight outside [1, 16]";
    return false;
  }
  if ((config.width == 0) != (config.height == 0)) {
    error = "width and height must both be zero or both positive";
    return false;
  }
  if (config.width < 0 || config.height < 0) {
    error = "negative geometry";
    return false;
  }
  if (config.width > 4096 || config.height > 4096) {
    error = "geometry above 4096";
    return false;
  }
  if (config.width > 0 &&
    ((config.width % 2) != 0 || (config.height % 2) != 0))
  {
    error = "width and height must be even";
    return false;
  }
  return true;
}

bool contains_idr(const std::vector<uint8_t> & data)
{
  for (size_t i = 0; i + 3 < data.size(); ++i) {
    if (data[i] != 0 || data[i + 1] != 0) {
      continue;
    }
    size_t header = 0;
    if (data[i + 2] == 1) {
      header = i + 3;
    } else if (data[i + 2] == 0 && i + 4 < data.size() && data[i + 3] == 1) {
      header = i + 4;
    } else {
      continue;
    }
    if (header < data.size() && (data[header] & 0x1f) == 5) {
      return true;
    }
  }
  return false;
}

uint32_t align16(uint32_t value)
{
  return (value + 15u) & ~15u;
}
}  // namespace

class MppVideoEncoder : public VideoEncoder
{
public:
  const char * name() const override {return "mpp";}

  bool open(const VideoEncoderConfig & config, std::string & error) override
  {
    if (configured_) {
      error = "encoder already open";
      return false;
    }
    if (!validate_config(config, error)) {
      return false;
    }
    config_ = config;
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_ = VideoEncoderStats{};
    }
    keyframe_requested_ = false;
    if (config.width > 0 && config.height > 0) {
      if (!initContext(
          static_cast<uint32_t>(config.width),
          static_cast<uint32_t>(config.height), error))
      {
        return false;
      }
    }
    configured_ = true;
    open_flag_.store(true);
    return true;
  }

  bool reconfigure(
    const VideoEncoderConfig & config, std::string & error) override
  {
    if (!configured_) {
      error = "encoder not open";
      return false;
    }
    if (!validate_config(config, error)) {
      return false;
    }
    const VideoEncoderConfig previous = config_;
    uint32_t target_width = width_.load();
    uint32_t target_height = height_.load();
    if (config.width > 0 && config.height > 0) {
      target_width = static_cast<uint32_t>(config.width);
      target_height = static_cast<uint32_t>(config.height);
    }
    config_ = config;
    if (!opened_) {
      if (config.width > 0 && config.height > 0) {
        if (!initContext(target_width, target_height, error)) {
          config_ = previous;
          return false;
        }
      }
      return true;
    }
    if (target_width == 0 || target_height == 0) {
      error = "invalid target geometry";
      config_ = previous;
      return false;
    }
    if (config.width > 0 && (target_width != width_.load() ||
      target_height != height_.load()) && !pending_.empty())
    {
      error = "geometry change while frames are in flight";
      config_ = previous;
      return false;
    }
    if (!applyGeometry(target_width, target_height, true, error)) {
      config_ = previous;
      return false;
    }
    return true;
  }

  bool putFrame(const FrameLease & lease, std::string & error) override
  {
    if (!configured_) {
      error = "encoder not open";
      return false;
    }
    const FrameMeta & meta = lease.meta();
    if (meta.format != PixelFormat::NV12) {
      error = "unsupported pixel format";
      return false;
    }
    if (meta.width == 0 || meta.height == 0) {
      error = "invalid frame geometry";
      return false;
    }
    if (!opened_) {
      if (config_.width > 0 &&
        (meta.width != static_cast<uint32_t>(config_.width) ||
        meta.height != static_cast<uint32_t>(config_.height)))
      {
        error = "frame geometry does not match configured encoder size";
        return false;
      }
      if (!initContext(meta.width, meta.height, error)) {
        return false;
      }
    } else if (meta.width != width_.load() || meta.height != height_.load()) {
      if (config_.width > 0 || config_.height > 0) {
        error = "frame geometry does not match configured encoder size";
        return false;
      }
      if (!pending_.empty()) {
        error = "geometry change while frames are in flight";
        return false;
      }
      if (!applyGeometry(meta.width, meta.height, true, error)) {
        return false;
      }
    }
    if (pending_.size() >= config_.max_in_flight) {
      error = "encoder input queue full";
      return false;
    }

    MppBuffer buffer = nullptr;
    bool imported = false;
    const bool layout_matches =
      meta.stride == hor_stride_ &&
      meta.aligned_height == ver_stride_ &&
      meta.uv_offset == uv_offset_ &&
      meta.buffer_bytes >= frame_bytes_ &&
      lease.capacity() >= frame_bytes_;
    if (lease.dmabuf_fd() >= 0 && layout_matches) {
      MppBufferInfo info;
      std::memset(&info, 0, sizeof(info));
      info.type = MPP_BUFFER_TYPE_EXT_DMA;
      info.size = frame_bytes_;
      info.fd = lease.dmabuf_fd();
      info.index = -1;
      if (mpp_buffer_import(&buffer, &info) == MPP_OK && buffer != nullptr) {
        imported = true;
      } else {
        buffer = nullptr;
      }
    }
    if (buffer == nullptr) {
      if (mpp_buffer_get(group_, &buffer, frame_bytes_) != MPP_OK ||
        buffer == nullptr)
      {
        error = "mpp_buffer_get failed";
        return false;
      }
      if (!copyFrame(lease, buffer, error)) {
        mpp_buffer_put(buffer);
        return false;
      }
    }

    MppFrame frame = nullptr;
    if (mpp_frame_init(&frame) != MPP_OK) {
      mpp_buffer_put(buffer);
      error = "mpp_frame_init failed";
      return false;
    }
    mpp_frame_set_width(frame, static_cast<RK_U32>(meta.width));
    mpp_frame_set_height(frame, static_cast<RK_U32>(meta.height));
    mpp_frame_set_hor_stride(frame, static_cast<RK_U32>(hor_stride_));
    mpp_frame_set_ver_stride(frame, static_cast<RK_U32>(ver_stride_));
    mpp_frame_set_fmt(frame, MPP_FMT_YUV420SP);
    mpp_frame_set_pts(frame, static_cast<RK_S64>(meta.capture_ts_mono_ns));
    mpp_frame_set_buffer(frame, buffer);
    mpp_frame_set_buf_size(frame, static_cast<RK_U32>(frame_bytes_));

    bool applied_idr = false;
    if (keyframe_requested_) {
      if (mpi_->control(ctx_, MPP_ENC_SET_IDR_FRAME, nullptr) == MPP_OK) {
        keyframe_requested_ = false;
        applied_idr = true;
      }
    }

    const MPP_RET ret = mpi_->encode_put_frame(ctx_, frame);
    if (ret != MPP_OK) {
      mpp_frame_deinit(&frame);
      mpp_buffer_put(buffer);
      error = "mpp encode_put_frame failed";
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.put_failures++;
      return false;
    }

    PendingInput input;
    input.lease = lease;
    input.buffer = buffer;
    input.frame_id = meta.frame_id;
    input.sequence = meta.sequence;
    input.capture_ts_mono_ns = meta.capture_ts_mono_ns;
    input.ros_stamp_ns = meta.ros_stamp_ns;
    input.width = meta.width;
    input.height = meta.height;
    pending_.push_back(std::move(input));

    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.frames_submitted++;
      stats_.in_flight = pending_.size();
      if (applied_idr) {
        stats_.idr_requests_applied++;
      }
      if (imported) {
        stats_.buffers_imported++;
      } else {
        stats_.buffers_copied++;
      }
    }
    return true;
  }

  bool pollAccessUnit(VideoAccessUnit & out) override
  {
    if (!mpi_ || !ctx_) {
      return false;
    }
    while (true) {
      MppPacket packet = nullptr;
      const MPP_RET ret = mpi_->encode_get_packet(ctx_, &packet);
      if (ret != MPP_OK || packet == nullptr) {
        return false;
      }
      const void * ptr = mpp_packet_get_pos(packet);
      const size_t length = mpp_packet_get_length(packet);
      if (ptr != nullptr && length > 0) {
        const auto * bytes = static_cast<const uint8_t *>(ptr);
        au_bytes_.insert(au_bytes_.end(), bytes, bytes + length);
      }
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.packets++;
      }
      const bool ends = mpp_packet_is_partition(packet) ?
        mpp_packet_is_eoi(packet) != 0 : true;
      if (!ends) {
        mpp_packet_deinit(&packet);
        continue;
      }
      MppMeta meta = mpp_packet_get_meta(packet);
      MppFrame input_frame = nullptr;
      if (meta != nullptr &&
        mpp_meta_get_frame(meta, KEY_INPUT_FRAME, &input_frame) == MPP_OK &&
        input_frame != nullptr)
      {
        mpp_frame_deinit(&input_frame);
      }
      mpp_packet_deinit(&packet);

      PendingInput input;
      bool have_input = false;
      if (!pending_.empty()) {
        input = std::move(pending_.front());
        pending_.pop_front();
        have_input = true;
      }
      if (input.buffer != nullptr) {
        mpp_buffer_put(input.buffer);
        input.buffer = nullptr;
      }

      VideoAccessUnit unit;
      unit.data = std::move(au_bytes_);
      au_bytes_.clear();
      unit.keyframe = contains_idr(unit.data);
      if (have_input) {
        unit.frame_id = input.frame_id;
        unit.sequence = input.sequence;
        unit.capture_ts_mono_ns = input.capture_ts_mono_ns;
        unit.ros_stamp_ns = input.ros_stamp_ns;
        unit.width = input.width;
        unit.height = input.height;
      }
      // Releasing the copied lease after the access unit is complete keeps
      // the capture buffer alive for the entire hardware encode.
      input.lease = FrameLease();
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.frames_encoded++;
        stats_.bytes_out += unit.data.size();
        if (unit.keyframe) {
          stats_.keyframes++;
        }
        stats_.in_flight = pending_.size();
      }
      out = std::move(unit);
      return true;
    }
  }

  void requestKeyframe() override
  {
    keyframe_requested_ = true;
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.keyframe_requests++;
  }

  void close() override
  {
    if (ctx_ != nullptr && mpi_ != nullptr) {
      for (int i = 0; i < 100 && !pending_.empty(); ++i) {
        VideoAccessUnit discarded;
        if (!pollAccessUnit(discarded)) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
      mpi_->reset(ctx_);
    }
    if (ctx_ != nullptr) {
      mpp_destroy(ctx_);
      ctx_ = nullptr;
      mpi_ = nullptr;
    }
    if (cfg_ != nullptr) {
      mpp_enc_cfg_deinit(cfg_);
      cfg_ = nullptr;
    }
    for (auto & input : pending_) {
      if (input.buffer != nullptr) {
        mpp_buffer_put(input.buffer);
        input.buffer = nullptr;
      }
    }
    pending_.clear();
    au_bytes_.clear();
    if (group_ != nullptr) {
      mpp_buffer_group_put(group_);
      group_ = nullptr;
    }
    opened_ = false;
    configured_ = false;
    open_flag_.store(false);
    width_.store(0);
    height_.store(0);
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.in_flight = 0;
    }
  }

  bool is_open() const override {return open_flag_.load();}
  uint32_t width() const override {return width_.load();}
  uint32_t height() const override {return height_.load();}

  VideoEncoderStats stats() const override
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
  }

private:
  struct PendingInput
  {
    FrameLease lease;
    MppBuffer buffer = nullptr;
    uint64_t frame_id = 0;
    uint64_t sequence = 0;
    int64_t capture_ts_mono_ns = 0;
    int64_t ros_stamp_ns = 0;
    uint32_t width = 0;
    uint32_t height = 0;
  };

  bool setCfg(MppEncCfg cfg, const char * key, int value)
  {
    return mpp_enc_cfg_set_s32(cfg, key, value) == MPP_OK;
  }

  bool applyConfigToCfg(
    MppEncCfg cfg, uint32_t width, uint32_t height, uint32_t hor_stride,
    uint32_t ver_stride, std::string & error)
  {
    bool ok = true;
    ok = ok && setCfg(cfg, "prep:width", static_cast<int>(width));
    ok = ok && setCfg(cfg, "prep:height", static_cast<int>(height));
    ok = ok && setCfg(cfg, "prep:hor_stride", static_cast<int>(hor_stride));
    ok = ok && setCfg(cfg, "prep:ver_stride", static_cast<int>(ver_stride));
    ok = ok && setCfg(cfg, "prep:format", MPP_FMT_YUV420SP);
    ok = ok && setCfg(cfg, "rc:mode", MPP_ENC_RC_MODE_CBR);
    ok = ok && setCfg(cfg, "rc:bps_target", config_.bitrate_bps);
    ok = ok && setCfg(cfg, "rc:bps_max", config_.bitrate_bps * 17 / 16);
    ok = ok && setCfg(cfg, "rc:bps_min", config_.bitrate_bps * 15 / 16);
    ok = ok && setCfg(cfg, "rc:fps_in_num", config_.fps);
    ok = ok && setCfg(cfg, "rc:fps_in_denom", 1);
    ok = ok && setCfg(cfg, "rc:fps_out_num", config_.fps);
    ok = ok && setCfg(cfg, "rc:fps_out_denom", 1);
    ok = ok && setCfg(cfg, "rc:gop", config_.resolved_gop_frames());
    ok = ok && setCfg(cfg, "rc:max_reenc_times", 0);
    ok = ok && setCfg(cfg, "rc:drop_mode", MPP_ENC_RC_DROP_FRM_DISABLED);
    ok = ok && setCfg(cfg, "rc:stats_time", 1);
    ok = ok && setCfg(cfg, "h264:profile", 66);
    ok = ok && setCfg(cfg, "h264:level", config_.level);
    ok = ok && setCfg(cfg, "h264:cabac_en", 0);
    ok = ok && setCfg(cfg, "h264:trans8x8", 0);
    ok = ok && setCfg(cfg, "h264:stream_type", 0);
    ok = ok && setCfg(cfg, "h264:constraint_set", (1 << 16) | 3);
    ok = ok && setCfg(cfg, "base:low_delay", 1);
    if (config_.low_delay_split) {
      ok = ok && setCfg(cfg, "split:out", MPP_ENC_SPLIT_OUT_LOWDELAY);
      ok = ok && setCfg(cfg, "split:mode", MPP_ENC_SPLIT_BY_BYTE);
      ok = ok && setCfg(cfg, "split:arg", config_.split_arg);
    }
    if (!ok) {
      error = "MPP encoder config key rejected";
    }
    return ok;
  }

  bool initContext(uint32_t width, uint32_t height, std::string & error)
  {
    if (ctx_ != nullptr) {
      return true;
    }
    if (width == 0 || height == 0) {
      error = "invalid encoder geometry";
      return false;
    }
    const uint32_t hor_stride = align16(width);
    const uint32_t ver_stride = align16(height);
    if (mpp_create(&ctx_, &mpi_) != MPP_OK) {
      error = "mpp_create failed";
      ctx_ = nullptr;
      mpi_ = nullptr;
      return false;
    }
    MppPollType in_timeout = MPP_POLL_NON_BLOCK;
    MppPollType out_timeout = MPP_POLL_NON_BLOCK;
    mpi_->control(ctx_, MPP_SET_INPUT_TIMEOUT, &in_timeout);
    mpi_->control(ctx_, MPP_SET_OUTPUT_TIMEOUT, &out_timeout);
    if (mpp_init(ctx_, MPP_CTX_ENC, MPP_VIDEO_CodingAVC) != MPP_OK) {
      error = "mpp_init failed";
      cleanupContext();
      return false;
    }
    if (mpp_enc_cfg_init(&cfg_) != MPP_OK) {
      error = "mpp_enc_cfg_init failed";
      cleanupContext();
      return false;
    }
    if (mpi_->control(ctx_, MPP_ENC_GET_CFG, cfg_) != MPP_OK) {
      error = "MPP_ENC_GET_CFG failed";
      cleanupContext();
      return false;
    }
    if (!applyConfigToCfg(cfg_, width, height, hor_stride, ver_stride, error)) {
      cleanupContext();
      return false;
    }
    if (mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg_) != MPP_OK) {
      error = "MPP_ENC_SET_CFG failed";
      cleanupContext();
      return false;
    }
    MppEncHeaderMode header_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    if (mpi_->control(ctx_, MPP_ENC_SET_HEADER_MODE, &header_mode) != MPP_OK) {
      error = "MPP_ENC_SET_HEADER_MODE failed";
      cleanupContext();
      return false;
    }
    if (mpp_buffer_group_get_internal(&group_, MPP_BUFFER_TYPE_DRM) != MPP_OK) {
      error = "mpp_buffer_group_get_internal failed";
      cleanupContext();
      return false;
    }
    width_.store(width);
    height_.store(height);
    hor_stride_ = hor_stride;
    ver_stride_ = ver_stride;
    uv_offset_ = static_cast<size_t>(hor_stride) * ver_stride;
    frame_bytes_ = uv_offset_ * 3 / 2;
    opened_ = true;
    return true;
  }

  bool applyGeometry(
    uint32_t width, uint32_t height, bool request_idr, std::string & error)
  {
    if (!opened_) {
      return initContext(width, height, error);
    }
    const uint32_t hor_stride = align16(width);
    const uint32_t ver_stride = align16(height);
    if (!applyConfigToCfg(cfg_, width, height, hor_stride, ver_stride, error)) {
      return false;
    }
    if (mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg_) != MPP_OK) {
      error = "MPP_ENC_SET_CFG (reconfigure) failed";
      return false;
    }
    MppEncHeaderMode header_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    if (mpi_->control(ctx_, MPP_ENC_SET_HEADER_MODE, &header_mode) != MPP_OK) {
      error = "MPP_ENC_SET_HEADER_MODE (reconfigure) failed";
      return false;
    }
    width_.store(width);
    height_.store(height);
    hor_stride_ = hor_stride;
    ver_stride_ = ver_stride;
    uv_offset_ = static_cast<size_t>(hor_stride) * ver_stride;
    frame_bytes_ = uv_offset_ * 3 / 2;
    if (request_idr) {
      if (mpi_->control(ctx_, MPP_ENC_SET_IDR_FRAME, nullptr) != MPP_OK) {
        error = "MPP_ENC_SET_IDR_FRAME failed";
        return false;
      }
      keyframe_requested_ = false;
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.reconfigures++;
      stats_.idr_requests_applied++;
    }
    return true;
  }

  bool copyFrame(
    const FrameLease & lease, MppBuffer buffer, std::string & error)
  {
    const FrameMeta & meta = lease.meta();
    if (meta.stride < meta.width || meta.uv_offset <
      static_cast<size_t>(meta.stride) * meta.height)
    {
      error = "frame layout is inconsistent";
      return false;
    }
    const size_t needed = meta.uv_offset +
      static_cast<size_t>(meta.stride) * (meta.height / 2);
    if (needed > lease.capacity()) {
      error = "frame buffer exceeds lease capacity";
      return false;
    }
    const uint8_t * src = static_cast<const uint8_t *>(lease.data());
    uint8_t * dst = static_cast<uint8_t *>(mpp_buffer_get_ptr(buffer));
    if (src == nullptr || dst == nullptr) {
      error = "frame buffer is not mapped";
      return false;
    }
    std::memset(dst, 0, uv_offset_);
    std::memset(dst + uv_offset_, 128, frame_bytes_ - uv_offset_);
    for (uint32_t row = 0; row < meta.height; ++row) {
      std::memcpy(
        dst + static_cast<size_t>(row) * hor_stride_,
        src + static_cast<size_t>(row) * meta.stride, meta.width);
    }
    const uint8_t * uv_src = src + meta.uv_offset;
    const uint8_t * uv_end = uv_src +
      static_cast<size_t>(meta.stride) * (meta.height / 2);
    if (uv_end > src + lease.capacity()) {
      error = "chroma plane exceeds lease capacity";
      return false;
    }
    for (uint32_t row = 0; row < meta.height / 2; ++row) {
      std::memcpy(
        dst + uv_offset_ + static_cast<size_t>(row) * hor_stride_,
        uv_src + static_cast<size_t>(row) * meta.stride, meta.width);
    }
    return true;
  }

  void cleanupContext()
  {
    if (ctx_ != nullptr) {
      if (mpi_ != nullptr) {
        mpi_->reset(ctx_);
      }
      mpp_destroy(ctx_);
      ctx_ = nullptr;
      mpi_ = nullptr;
    }
    if (cfg_ != nullptr) {
      mpp_enc_cfg_deinit(cfg_);
      cfg_ = nullptr;
    }
    if (group_ != nullptr) {
      mpp_buffer_group_put(group_);
      group_ = nullptr;
    }
    opened_ = false;
  }

  VideoEncoderConfig config_;
  bool configured_ = false;
  bool opened_ = false;
  std::atomic<bool> open_flag_{false};
  MppCtx ctx_ = nullptr;
  MppApi * mpi_ = nullptr;
  MppEncCfg cfg_ = nullptr;
  MppBufferGroup group_ = nullptr;
  std::atomic<uint32_t> width_{0};
  std::atomic<uint32_t> height_{0};
  uint32_t hor_stride_ = 0;
  uint32_t ver_stride_ = 0;
  size_t uv_offset_ = 0;
  size_t frame_bytes_ = 0;
  std::deque<PendingInput> pending_;
  std::vector<uint8_t> au_bytes_;
  bool keyframe_requested_ = false;
  mutable std::mutex stats_mutex_;
  VideoEncoderStats stats_;
};
#else
namespace
{
void mpp_unavailable_note()
{
}
}  // namespace
#endif

std::unique_ptr<VideoEncoder> make_h264_video_encoder(std::string & error)
{
  error.clear();
#if ROBOT_WEBRTC_HAVE_MPP
  return std::make_unique<MppVideoEncoder>();
#else
  (void)mpp_unavailable_note;
  error = "Rockchip MPP is not available in this build";
  return nullptr;
#endif
}
}  // namespace robot_webrtc::av
