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
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/features.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"

#if ROBOT_WEBRTC_HAVE_FFMPEG
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/opt.h>
}
#endif

namespace robot_webrtc::av
{
namespace
{
bool valid_encoder_config(const VideoEncoderConfig & config, std::string & error)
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
  if (config.width <= 0 || config.height <= 0) {
    error = "software encoder requires explicit geometry";
    return false;
  }
  if ((config.width % 2) != 0 || (config.height % 2) != 0 ||
    config.width > 4096 || config.height > 4096)
  {
    error = "software encoder geometry must be even and <= 4096";
    return false;
  }
  return true;
}

#if ROBOT_WEBRTC_HAVE_FFMPEG
class X264VideoEncoder : public VideoEncoder
{
public:
  ~X264VideoEncoder() override {close();}

  const char * name() const override {return "x264";}

  bool open(const VideoEncoderConfig & config, std::string & error) override
  {
    error.clear();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (open_) {
        error = "encoder already open";
        return false;
      }
    }
    if (!valid_encoder_config(config, error)) {
      return false;
    }
    const AVCodec * codec = avcodec_find_encoder_by_name("libx264");
    if (codec == nullptr) {
      error = "libx264 encoder not available in FFmpeg";
      return false;
    }
    AVCodecContext * ctx = avcodec_alloc_context3(codec);
    if (ctx == nullptr) {
      error = "avcodec_alloc_context3 failed";
      return false;
    }
    ctx->width = config.width;
    ctx->height = config.height;
    ctx->time_base = AVRational{1, config.fps};
    ctx->framerate = AVRational{config.fps, 1};
    ctx->pix_fmt = AV_PIX_FMT_NV12;
    ctx->bit_rate = config.bitrate_bps;
    ctx->rc_max_rate = config.bitrate_bps;
    ctx->rc_buffer_size = std::max(1, config.bitrate_bps / 2);
    const int gop = config.gop_frames > 0 ? config.gop_frames : config.fps;
    ctx->gop_size = gop;
    ctx->max_b_frames = 0;
    ctx->profile = FF_PROFILE_H264_CONSTRAINED_BASELINE;
    ctx->level = 31;
    ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    av_opt_set(ctx->priv_data, "preset", "veryfast", 0);
    av_opt_set(ctx->priv_data, "tune", "zerolatency", 0);
    // x264 ignores ctx->profile; the private option selects Constrained
    // Baseline (verified with ffprobe on the board benchmark).
    av_opt_set(ctx->priv_data, "profile", "baseline", 0);
    av_opt_set(
      ctx->priv_data, "x264-params",
      "repeat-headers=1:annexb=1:scenecut=0", 0);
    const int open_ret = avcodec_open2(ctx, codec, nullptr);
    if (open_ret < 0) {
      avcodec_free_context(&ctx);
      error = "avcodec_open2(libx264) failed";
      return false;
    }
    AVFrame * frame = av_frame_alloc();
    AVPacket * packet = av_packet_alloc();
    if (frame == nullptr || packet == nullptr) {
      if (frame != nullptr) {
        av_frame_free(&frame);
      }
      if (packet != nullptr) {
        av_packet_free(&packet);
      }
      avcodec_free_context(&ctx);
      error = "av_frame_alloc/av_packet_alloc failed";
      return false;
    }
    frame->format = ctx->pix_fmt;
    frame->width = ctx->width;
    frame->height = ctx->height;
    if (av_frame_get_buffer(frame, 32) < 0) {
      av_frame_free(&frame);
      av_packet_free(&packet);
      avcodec_free_context(&ctx);
      error = "av_frame_get_buffer failed";
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ctx_ = ctx;
      frame_ = frame;
      packet_ = packet;
      config_ = config;
      width_ = static_cast<uint32_t>(config.width);
      height_ = static_cast<uint32_t>(config.height);
      frame_index_ = 0;
      force_idr_ = true;
      pending_.clear();
      stats_ = VideoEncoderStats{};
      open_ = true;
    }
    return true;
  }

  bool reconfigure(
    const VideoEncoderConfig & config, std::string & error) override
  {
    if (!is_open()) {
      error = "encoder not open";
      return false;
    }
    const uint64_t reconfigures = stats().reconfigures;
    close();
    if (!open(config, error)) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.reconfigures = reconfigures + 1;
    return true;
  }

  bool putFrame(const FrameLease & lease, std::string & error) override
  {
    error.clear();
    if (!lease.valid()) {
      error = "invalid frame lease";
      return false;
    }
    const FrameMeta & meta = lease.meta();
    if (meta.format != PixelFormat::NV12) {
      error = "unsupported pixel format for software encoder";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!open_ || ctx_ == nullptr || frame_ == nullptr || packet_ == nullptr) {
      error = "encoder not open";
      return false;
    }
    if (meta.width != width_ || meta.height != height_) {
      error = "frame geometry does not match configured encoder size";
      return false;
    }
    const auto * source = static_cast<const uint8_t *>(lease.data());
    if (source == nullptr || lease.capacity() == 0) {
      error = "source frame is not CPU mapped";
      return false;
    }
    const uint32_t source_stride = meta.stride != 0 ? meta.stride : meta.width;
    const uint32_t source_aligned = meta.aligned_height != 0 ?
      meta.aligned_height : meta.height;
    const size_t source_uv_offset = meta.uv_offset != 0 ?
      meta.uv_offset : static_cast<size_t>(source_stride) * source_aligned;
    const size_t uv_rows = (meta.height + 1) / 2;
    if (source_uv_offset + static_cast<size_t>(source_stride) * uv_rows >
      lease.capacity())
    {
      error = "source frame buffer is too small";
      return false;
    }
    if (av_frame_make_writable(frame_) < 0) {
      error = "av_frame_make_writable failed";
      return false;
    }
    for (uint32_t row = 0; row < meta.height; ++row) {
      std::memcpy(
        frame_->data[0] + static_cast<size_t>(row) * frame_->linesize[0],
        source + static_cast<size_t>(row) * source_stride, meta.width);
    }
    for (uint32_t row = 0; row < uv_rows; ++row) {
      std::memcpy(
        frame_->data[1] + static_cast<size_t>(row) * frame_->linesize[1],
        source + source_uv_offset + static_cast<size_t>(row) * source_stride,
        meta.width);
    }
    frame_->pts = static_cast<int64_t>(frame_index_++);
    frame_->pict_type = force_idr_ ?
      AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    if (force_idr_) {
      stats_.idr_requests_applied++;
      force_idr_ = false;
    }
    const int send_ret = avcodec_send_frame(ctx_, frame_);
    if (send_ret < 0) {
      error = "avcodec_send_frame failed";
      return false;
    }
    VideoAccessUnit unit;
    unit.frame_id = meta.frame_id;
    unit.sequence = meta.sequence;
    unit.capture_ts_mono_ns = meta.capture_ts_mono_ns;
    unit.ros_stamp_ns = meta.ros_stamp_ns;
    unit.submit_ts_mono_ns = meta.encode_submit_ts_mono_ns;
    unit.width = meta.width;
    unit.height = meta.height;
    unit.meta = meta;
    while (true) {
      const int recv_ret = avcodec_receive_packet(ctx_, packet_);
      if (recv_ret == AVERROR(EAGAIN) || recv_ret == AVERROR_EOF) {
        break;
      }
      if (recv_ret < 0) {
        error = "avcodec_receive_packet failed";
        return false;
      }
      unit.data.insert(
        unit.data.end(), packet_->data, packet_->data + packet_->size);
      if ((packet_->flags & AV_PKT_FLAG_KEY) != 0) {
        unit.keyframe = true;
      }
      stats_.packets++;
      stats_.bytes_out += static_cast<uint64_t>(packet_->size);
      av_packet_unref(packet_);
    }
    stats_.frames_submitted++;
    if (!unit.data.empty()) {
      stats_.frames_encoded++;
      if (unit.keyframe) {
        stats_.keyframes++;
      }
      stats_.in_flight = pending_.size() + 1;
      pending_.push_back(std::move(unit));
    }
    return true;
  }

  bool pollAccessUnit(VideoAccessUnit & out) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_.empty()) {
      return false;
    }
    out = std::move(pending_.front());
    pending_.pop_front();
    stats_.in_flight = pending_.size();
    return true;
  }

  void requestKeyframe() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    force_idr_ = true;
  }

  void close() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.clear();
    if (packet_ != nullptr) {
      av_packet_free(&packet_);
    }
    if (frame_ != nullptr) {
      av_frame_free(&frame_);
    }
    if (ctx_ != nullptr) {
      avcodec_free_context(&ctx_);
    }
    open_ = false;
    stats_.in_flight = 0;
  }

  bool is_open() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return open_;
  }

  uint32_t width() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return width_;
  }

  uint32_t height() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return height_;
  }

  VideoEncoderStats stats() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

private:
  mutable std::mutex mutex_;
  bool open_ = false;
  AVCodecContext * ctx_ = nullptr;
  AVFrame * frame_ = nullptr;
  AVPacket * packet_ = nullptr;
  VideoEncoderConfig config_;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
  uint64_t frame_index_ = 0;
  bool force_idr_ = true;
  std::deque<VideoAccessUnit> pending_;
  VideoEncoderStats stats_;
};
#endif
}  // namespace

std::unique_ptr<VideoEncoder> make_software_h264_video_encoder(std::string & error)
{
  error.clear();
#if ROBOT_WEBRTC_HAVE_FFMPEG
  if (avcodec_find_encoder_by_name("libx264") == nullptr) {
    error = "libx264 encoder not available in FFmpeg";
    return nullptr;
  }
  return std::make_unique<X264VideoEncoder>();
#else
  error = "FFmpeg libavcodec not available in this build";
  return nullptr;
#endif
}

bool software_h264_encoder_available()
{
#if ROBOT_WEBRTC_HAVE_FFMPEG
  return avcodec_find_encoder_by_name("libx264") != nullptr;
#else
  return false;
#endif
}
}  // namespace robot_webrtc::av
