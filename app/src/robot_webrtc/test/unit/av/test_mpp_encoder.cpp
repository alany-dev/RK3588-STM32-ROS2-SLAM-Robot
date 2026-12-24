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
#include <gtest/gtest.h>

#include <linux/dma-buf.h>
#include <sys/ioctl.h>

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/av/frame/dma_buffer.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace
{
using robot_webrtc::av::EncodeOutput;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::DmaHeapBuffer;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::FramePriority;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoAccessUnitPtr;
using robot_webrtc::av::VideoEncoder;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::make_h264_video_encoder;

void dmabufSync(int fd, uint64_t flags)
{
  if (fd < 0) {
    return;
  }
  dma_buf_sync sync;
  std::memset(&sync, 0, sizeof(sync));
  sync.flags = flags;
  ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
}

struct NalUnit
{
  int type = 0;
  std::vector<uint8_t> payload;  // starting at the NAL header byte
};

std::vector<NalUnit> parseNalUnits(const std::vector<uint8_t> & data)
{
  std::vector<NalUnit> units;
  size_t pos = 0;
  while (pos + 3 < data.size()) {
    size_t start = 0;
    size_t header = 0;
    const bool three_byte_start =
      data[pos] == 0 && data[pos + 1] == 0 && data[pos + 2] == 1;
    const bool four_byte_start =
      pos + 4 < data.size() && data[pos] == 0 && data[pos + 1] == 0 &&
      data[pos + 2] == 0 && data[pos + 3] == 1;
    if (three_byte_start) {
      start = pos;
      header = pos + 3;
    } else if (four_byte_start) {
      start = pos;
      header = pos + 4;
    } else {
      pos++;
      continue;
    }
    if (header >= data.size()) {
      break;
    }
    size_t next = header + 1;
    while (next + 3 < data.size()) {
      if (data[next] == 0 && data[next + 1] == 0 &&
        (data[next + 2] == 1 ||
        (next + 3 < data.size() && data[next + 2] == 0 && data[next + 3] == 1)))
      {
        break;
      }
      next++;
    }
    if (next + 3 >= data.size()) {
      next = data.size();
    }
    NalUnit unit;
    unit.type = data[header] & 0x1f;
    unit.payload.assign(data.begin() + header, data.begin() + next);
    units.push_back(std::move(unit));
    pos = next;
    (void)start;
  }
  return units;
}

class BitReader
{
public:
  explicit BitReader(const std::vector<uint8_t> & rbsp)
  : data_(rbsp) {}

  bool readBit(uint32_t & bit)
  {
    if (byte_ >= data_.size()) {
      return false;
    }
    bit = (data_[byte_] >> (7 - bit_)) & 1u;
    bit_++;
    if (bit_ == 8) {
      bit_ = 0;
      byte_++;
    }
    return true;
  }

  bool readUE(uint32_t & value)
  {
    uint32_t zeros = 0;
    uint32_t bit = 0;
    while (true) {
      if (!readBit(bit)) {
        return false;
      }
      if (bit == 1u) {
        break;
      }
      zeros++;
      if (zeros > 31) {
        return false;
      }
    }
    uint32_t result = 0;
    for (uint32_t i = 0; i < zeros; ++i) {
      if (!readBit(bit)) {
        return false;
      }
      result = (result << 1) | bit;
    }
    value = ((1u << zeros) - 1u) + result;
    return true;
  }

private:
  const std::vector<uint8_t> & data_;
  size_t byte_ = 0;
  int bit_ = 0;
};

std::vector<uint8_t> rbspFromNal(const std::vector<uint8_t> & nal)
{
  std::vector<uint8_t> rbsp;
  rbsp.reserve(nal.size());
  for (size_t i = 1; i < nal.size(); ++i) {
    if (i + 2 < nal.size() && nal[i] == 0 && nal[i + 1] == 0 &&
      nal[i + 2] == 3)
    {
      rbsp.push_back(0);
      rbsp.push_back(0);
      i += 2;
    } else {
      rbsp.push_back(nal[i]);
    }
  }
  return rbsp;
}

struct AuSummary
{
  bool has_idr = false;
  bool has_sps = false;
  bool has_pps = false;
  bool has_b_slice = false;
  bool slice_parse_ok = true;
  int profile_idc = 0;
  int constraint_flags = 0;
  int level_idc = 0;
  int vcl_count = 0;
  int nal_types = 0;
};

AuSummary inspectAccessUnit(const std::vector<uint8_t> & data)
{
  AuSummary summary;
  for (const auto & nal : parseNalUnits(data)) {
    summary.nal_types++;
    if (nal.type == 5) {
      summary.has_idr = true;
    } else if (nal.type == 7) {
      summary.has_sps = true;
      if (nal.payload.size() >= 4) {
        summary.profile_idc = nal.payload[1];
        summary.constraint_flags = nal.payload[2];
        summary.level_idc = nal.payload[3];
      }
    } else if (nal.type == 8) {
      summary.has_pps = true;
    }
    if (nal.type == 1 || nal.type == 5) {
      summary.vcl_count++;
      const std::vector<uint8_t> rbsp = rbspFromNal(nal.payload);
      BitReader reader(rbsp);
      uint32_t first_mb = 0;
      uint32_t slice_type = 0;
      if (!reader.readUE(first_mb) || !reader.readUE(slice_type)) {
        summary.slice_parse_ok = false;
        continue;
      }
      (void)first_mb;
      if (slice_type % 5 == 1) {
        summary.has_b_slice = true;
      }
    }
  }
  return summary;
}

class MppTestSource
{
public:
  MppTestSource(
    uint32_t width, uint32_t height, size_t capacity, bool use_dma)
  : width_(width),
    height_(height),
    stride_(width),
    aligned_height_((height + 15u) & ~15u),
    uv_offset_(static_cast<size_t>(stride_) * aligned_height_),
    bytes_(uv_offset_ * 3 / 2),
    pool_(capacity, "mpp_test", 500'000'000)
  {
    base_.resize(static_cast<size_t>(width_) * height_);
    for (uint32_t y = 0; y < height_; ++y) {
      for (uint32_t x = 0; x < width_; ++x) {
        uint32_t v = (x * 73856093u) ^ (y * 19349663u);
        v ^= v >> 13;
        v *= 0x5bd1e995u;
        v ^= v >> 15;
        base_[static_cast<size_t>(y) * width_ + x] =
          static_cast<uint8_t>((v + x + y) & 0xff);
      }
    }
    if (use_dma) {
      dma_buffers_.reserve(capacity);
      for (size_t i = 0; i < capacity; ++i) {
        DmaHeapBuffer buffer;
        std::string error;
        if (!buffer.allocate("/dev/dma_heap/cma", bytes_, error)) {
          dma_error_ = error;
          dma_buffers_.clear();
          break;
        }
        pool_.set_buffer(
          static_cast<uint32_t>(i), buffer.fd(), buffer.data(), buffer.length());
        dma_buffers_.push_back(std::move(buffer));
      }
    }
    if (dma_buffers_.empty()) {
      host_buffers_.resize(capacity);
      for (size_t i = 0; i < capacity; ++i) {
        host_buffers_[i].assign(bytes_, 0);
        pool_.set_buffer(
          static_cast<uint32_t>(i), -1, host_buffers_[i].data(),
          host_buffers_[i].size());
      }
    }
    uses_dma_ = !dma_buffers_.empty();
  }

  FrameLease acquireAndFill(uint64_t frame_index, int64_t now_ns)
  {
    robot_webrtc::av::CaptureMetaParams params;
    params.frame_id = next_frame_id_++;
    params.sequence = params.frame_id;
    params.capture_ts_mono_ns = now_ns;
    params.width = width_;
    params.height = height_;
    params.stride = stride_;
    params.aligned_height = aligned_height_;
    params.buffer_bytes = bytes_;
    params.uv_offset = uv_offset_;
    params.ros_frame_id = "mpp_test_frame";
    params.camera_model = "mpp_test_camera";
    params.calibration_version = "test";
    const FrameMeta meta = robot_webrtc::av::make_capture_meta(params);
    FrameLease lease = pool_.acquire(meta, "mpp_test", now_ns, FramePriority::kHigh);
    if (!lease.valid()) {
      return lease;
    }
    fillFrame(lease, frame_index);
    return lease;
  }

  bool usesDma() const {return uses_dma_;}
  const std::string & dmaError() const {return dma_error_;}
  FramePool & pool() {return pool_;}
  uint32_t width() const {return width_;}
  uint32_t height() const {return height_;}

private:
  void fillFrame(const FrameLease & lease, uint64_t frame_index)
  {
    uint8_t * dst = static_cast<uint8_t *>(lease.data());
    const int fd = lease.dmabuf_fd();
    dmabufSync(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    const uint32_t shift = static_cast<uint32_t>((frame_index * 3) % width_);
    for (uint32_t y = 0; y < height_; ++y) {
      const uint8_t * src = base_.data() + static_cast<size_t>(y) * width_;
      uint8_t * row = dst + static_cast<size_t>(y) * stride_;
      const uint32_t first = width_ - shift;
      std::memcpy(row, src + shift, first);
      if (shift > 0) {
        std::memcpy(row + first, src, shift);
      }
    }
    for (uint32_t y = 0; y < height_ / 2; ++y) {
      std::memset(
        dst + uv_offset_ + static_cast<size_t>(y) * stride_, 128, width_);
    }
    dmabufSync(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
  }

  uint32_t width_;
  uint32_t height_;
  uint32_t stride_;
  uint32_t aligned_height_;
  size_t uv_offset_;
  size_t bytes_;
  FramePool pool_;
  std::vector<uint8_t> base_;
  std::vector<std::vector<uint8_t>> host_buffers_;
  std::vector<DmaHeapBuffer> dma_buffers_;
  bool uses_dma_ = false;
  std::string dma_error_;
  uint64_t next_frame_id_ = 1;
};

bool waitForAccessUnit(
  VideoEncoder & encoder, VideoAccessUnit & out, int timeout_ms = 1000)
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (encoder.pollAccessUnit(out)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return encoder.pollAccessUnit(out);
}

bool encodeOne(
  VideoEncoder & encoder, MppTestSource & source, uint64_t frame_index,
  VideoAccessUnit & out, std::string & error)
{
  FrameLease lease = source.acquireAndFill(
    frame_index, 1'000'000'000LL + static_cast<int64_t>(frame_index) * 33'333'333LL);
  if (!lease.valid()) {
    error = "frame pool exhausted";
    return false;
  }
  bool accepted = encoder.putFrame(lease, error);
  for (int attempt = 0; !accepted && attempt < 20; ++attempt) {
    VideoAccessUnit discarded;
    waitForAccessUnit(encoder, discarded, 100);
    accepted = encoder.putFrame(lease, error);
  }
  lease = FrameLease();
  if (!accepted) {
    return false;
  }
  if (!waitForAccessUnit(encoder, out, 1000)) {
    error = "timed out waiting for access unit";
    return false;
  }
  return true;
}

VideoEncoderConfig config1080p()
{
  VideoEncoderConfig config;
  config.fps = 30;
  config.bitrate_bps = 4'000'000;
  config.gop_frames = 30;
  config.level = 40;
  config.low_delay_split = true;
  config.split_arg = 8192;
  config.max_in_flight = 4;
  return config;
}

std::string readProcStatusValue(const std::string & key)
{
  std::ifstream input("/proc/self/status");
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind(key, 0) == 0) {
      return line;
    }
  }
  return std::string();
}

int countOpenFds()
{
  int count = 0;
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/fd", error)) {
    (void)entry;
    count++;
  }
  return count;
}

int countThreads()
{
  int count = 0;
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/task", error)) {
    (void)entry;
    count++;
  }
  return count;
}

uint64_t parseRssKb(const std::string & line)
{
  const size_t pos = line.find_first_of("0123456789");
  if (pos == std::string::npos) {
    return 0;
  }
  return std::strtoull(line.c_str() + pos, nullptr, 10);
}

TEST(MppEncoder, Encodes1080p30ConstrainedBaselineWithoutBFrames)
{
  std::string error;
  std::unique_ptr<VideoEncoder> encoder = make_h264_video_encoder(error);
  ASSERT_TRUE(encoder) << error;
  MppTestSource source(1920, 1080, 4, false);
  ASSERT_FALSE(source.usesDma());
  ASSERT_TRUE(encoder->open(config1080p(), error)) << error;

  const int kFrames = 90;
  std::vector<int> key_indices;
  uint64_t total_bytes = 0;
  bool first_checked = false;
  for (int index = 0; index < kFrames; ++index) {
    if (index == 45) {
      encoder->requestKeyframe();
    }
    VideoAccessUnit unit;
    ASSERT_TRUE(encodeOne(*encoder, source, index, unit, error)) << error;
    const AuSummary summary = inspectAccessUnit(unit.data);
    EXPECT_TRUE(summary.slice_parse_ok) << "index " << index;
    EXPECT_FALSE(summary.has_b_slice) << "B frame at index " << index;
    EXPECT_GT(summary.vcl_count, 0) << "no VCL NAL at index " << index;
    if (unit.keyframe) {
      key_indices.push_back(index);
      EXPECT_TRUE(summary.has_idr) << "keyframe without IDR at index " << index;
    }
    if (!first_checked) {
      first_checked = true;
      EXPECT_TRUE(summary.has_sps);
      EXPECT_TRUE(summary.has_pps);
      EXPECT_EQ(summary.profile_idc, 66);
      EXPECT_NE(summary.constraint_flags & 0x40, 0);
      EXPECT_EQ(summary.level_idc, 40);
      EXPECT_EQ(unit.width, 1920u);
      EXPECT_EQ(unit.height, 1080u);
    }
    total_bytes += unit.size_bytes();
    EXPECT_EQ(source.pool().stats().slots_leased, 0u);
  }
  EXPECT_EQ(key_indices.size() >= 3u, true);
  EXPECT_NE(std::find(key_indices.begin(), key_indices.end(), 0), key_indices.end());
  EXPECT_NE(std::find(key_indices.begin(), key_indices.end(), 30), key_indices.end());
  EXPECT_NE(std::find(key_indices.begin(), key_indices.end(), 45), key_indices.end());

  const auto stats = encoder->stats();
  EXPECT_EQ(stats.frames_submitted, static_cast<uint64_t>(kFrames));
  EXPECT_EQ(stats.frames_encoded, static_cast<uint64_t>(kFrames));
  EXPECT_EQ(stats.put_failures, 0u);
  EXPECT_EQ(stats.buffers_copied, static_cast<uint64_t>(kFrames));
  EXPECT_EQ(stats.buffers_imported, 0u);
  EXPECT_EQ(stats.in_flight, 0u);
  EXPECT_EQ(
    source.pool().stats().leases_released,
    source.pool().stats().leases_created);
  const double average_mbps =
    static_cast<double>(total_bytes) * 8.0 / (static_cast<double>(kFrames) / 30.0) / 1e6;
  std::printf(
    "MPP 1080p30: frames=%d bytes=%" PRIu64 " avg_mbps=%.2f keyframes=%zu\n",
    kFrames, total_bytes, average_mbps, key_indices.size());
  EXPECT_GT(average_mbps, 0.5);
  EXPECT_LT(average_mbps, 12.0);
  encoder->close();
}

TEST(MppEncoder, ImportsDmaBufFramesWithoutCopy)
{
  std::string error;
  std::unique_ptr<VideoEncoder> encoder = make_h264_video_encoder(error);
  ASSERT_TRUE(encoder) << error;
  MppTestSource source(1920, 1080, 4, true);
  if (!source.usesDma()) {
    GTEST_SKIP() << "DMA heap unavailable: " << source.dmaError();
  }
  ASSERT_TRUE(encoder->open(config1080p(), error)) << error;
  for (int index = 0; index < 10; ++index) {
    VideoAccessUnit unit;
    ASSERT_TRUE(encodeOne(*encoder, source, index, unit, error)) << error;
    const AuSummary summary = inspectAccessUnit(unit.data);
    EXPECT_FALSE(summary.has_b_slice);
    EXPECT_TRUE(summary.has_idr || index > 0);
    EXPECT_EQ(source.pool().stats().slots_leased, 0u);
  }
  const auto stats = encoder->stats();
  EXPECT_EQ(stats.frames_encoded, 10u);
  EXPECT_EQ(stats.buffers_imported, 10u);
  EXPECT_EQ(stats.buffers_copied, 0u);
  EXPECT_EQ(stats.put_failures, 0u);
  EXPECT_EQ(
    source.pool().stats().leases_released,
    source.pool().stats().leases_created);
  encoder->close();
}

TEST(MppEncoder, ReconfiguresGeometryAndRequestsIdr)
{
  std::string error;
  std::unique_ptr<VideoEncoder> encoder = make_h264_video_encoder(error);
  ASSERT_TRUE(encoder) << error;
  MppTestSource source1080(1920, 1080, 4, false);
  ASSERT_TRUE(encoder->open(config1080p(), error)) << error;
  for (int index = 0; index < 5; ++index) {
    VideoAccessUnit unit;
    ASSERT_TRUE(encodeOne(*encoder, source1080, index, unit, error)) << error;
  }

  VideoEncoderConfig next = config1080p();
  next.width = 1280;
  next.height = 720;
  next.fps = 21;
  next.bitrate_bps = 2'800'000;
  next.gop_frames = 21;
  ASSERT_TRUE(encoder->reconfigure(next, error)) << error;
  EXPECT_EQ(encoder->width(), 1280u);
  EXPECT_EQ(encoder->height(), 720u);

  MppTestSource source720(1280, 720, 4, false);
  VideoAccessUnit unit;
  ASSERT_TRUE(encodeOne(*encoder, source720, 0, unit, error)) << error;
  EXPECT_TRUE(unit.keyframe);
  const AuSummary summary = inspectAccessUnit(unit.data);
  EXPECT_EQ(summary.profile_idc, 66);
  EXPECT_EQ(summary.level_idc, 40);
  EXPECT_FALSE(summary.has_b_slice);
  EXPECT_EQ(unit.width, 1280u);
  EXPECT_EQ(unit.height, 720u);
  EXPECT_GE(encoder->stats().reconfigures, 1u);
  EXPECT_EQ(encoder->stats().in_flight, 0u);
  EXPECT_EQ(
    source720.pool().stats().leases_released,
    source720.pool().stats().leases_created);
  encoder->close();
}

TEST(MppEncoder, ProjectedSoak)
{
  const char * soak_env = std::getenv("ROBOT_WEBRTC_MPP_SOAK_SECONDS");
  if (soak_env == nullptr || std::atoi(soak_env) <= 0) {
    GTEST_SKIP() << "set ROBOT_WEBRTC_MPP_SOAK_SECONDS to run the board soak";
  }
  const int seconds = std::atoi(soak_env);
  std::string error;
  std::unique_ptr<VideoEncoder> encoder = make_h264_video_encoder(error);
  ASSERT_TRUE(encoder) << error;

  MppTestSource source(1920, 1080, 4, true);
  const bool use_dma = source.usesDma();
  ASSERT_TRUE(encoder->open(config1080p(), error)) << error;
  const std::string rss_before = readProcStatusValue("VmRSS:");
  const int fds_before = countOpenFds();
  const int threads_before = countThreads();

  const auto start = std::chrono::steady_clock::now();
  auto next_frame = start;
  const auto end = start + std::chrono::seconds(seconds);
  uint64_t frame_index = 0;
  uint64_t aus = 0;
  uint64_t keyframes = 0;
  uint64_t bytes = 0;
  uint64_t put_failures = 0;
  bool b_frames = false;
  while (std::chrono::steady_clock::now() < end) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_frame) {
      FrameLease lease = source.acquireAndFill(
        frame_index, 1'000'000'000LL + static_cast<int64_t>(frame_index) * 33'333'333LL);
      if (!lease.valid()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      bool accepted = encoder->putFrame(lease, error);
      for (int attempt = 0; !accepted && attempt < 50; ++attempt) {
        VideoAccessUnit drained;
        if (encoder->pollAccessUnit(drained)) {
          aus++;
          bytes += drained.size_bytes();
          if (drained.keyframe) {
            keyframes++;
          }
          if (inspectAccessUnit(drained.data).has_b_slice) {
            b_frames = true;
          }
        }
        accepted = encoder->putFrame(lease, error);
      }
      if (!accepted) {
        put_failures++;
      } else {
        frame_index++;
      }
      lease = FrameLease();
      next_frame += std::chrono::microseconds(33333);
      if (next_frame < now - std::chrono::milliseconds(200)) {
        next_frame = now + std::chrono::microseconds(33333);
      }
    }
    VideoAccessUnit unit;
    while (encoder->pollAccessUnit(unit)) {
      aus++;
      bytes += unit.size_bytes();
      if (unit.keyframe) {
        keyframes++;
      }
      if (inspectAccessUnit(unit.data).has_b_slice) {
        b_frames = true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto drain_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (encoder->stats().in_flight > 0 &&
    std::chrono::steady_clock::now() < drain_deadline)
  {
    VideoAccessUnit unit;
    while (encoder->pollAccessUnit(unit)) {
      aus++;
      bytes += unit.size_bytes();
      if (unit.keyframe) {
        keyframes++;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto encoder_stats = encoder->stats();
  encoder->close();
  const std::string rss_after = readProcStatusValue("VmRSS:");
  const int fds_after = countOpenFds();
  const int threads_after = countThreads();
  EXPECT_FALSE(b_frames);
  EXPECT_EQ(put_failures, 0u);
  EXPECT_EQ(encoder_stats.in_flight, 0u);
  EXPECT_GE(aus, static_cast<uint64_t>(seconds) * 20);
  EXPECT_GE(keyframes, 1u);
  EXPECT_EQ(
    source.pool().stats().leases_released,
    source.pool().stats().leases_created);
  EXPECT_EQ(source.pool().stats().slots_leased, 0u);
  EXPECT_LE(fds_after, fds_before + 8);
  EXPECT_LE(threads_after, threads_before + 2);
  EXPECT_LE(parseRssKb(rss_after), parseRssKb(rss_before) + 32 * 1024);
  std::printf(
    "MPP soak: seconds=%d dma=%s put=%" PRIu64 " aus=%" PRIu64
    " keyframes=%" PRIu64 " mbps=%.2f put_failures=%" PRIu64
    " fds=%d->%d threads=%d->%d\n",
    seconds, use_dma ? "yes" : "no", frame_index, aus, keyframes,
    static_cast<double>(bytes) * 8.0 / static_cast<double>(seconds) / 1e6,
    put_failures, fds_before, fds_after, threads_before, threads_after);
  std::printf("MPP soak RSS: %s -> %s\n", rss_before.c_str(), rss_after.c_str());
}
TEST(MppEncoder, StageProjectedSoak)
{
  const char * soak_env = std::getenv("ROBOT_WEBRTC_MPP_SOAK_SECONDS");
  if (soak_env == nullptr || std::atoi(soak_env) <= 0) {
    GTEST_SKIP() << "set ROBOT_WEBRTC_MPP_SOAK_SECONDS to run the AV encode soak";
  }
  const int seconds = std::atoi(soak_env);
  std::string error;
  std::unique_ptr<VideoEncoder> encoder = make_h264_video_encoder(error);
  ASSERT_TRUE(encoder) << error;
  EncodeStageConfig config;
  config.encoder = config1080p();
  config.max_pending_frames = 2;
  config.max_queue_bytes = 4 * 1024 * 1024;
  EncodeStage stage(config, std::move(encoder), &robot_webrtc::common::monotonic_now_ns);
  ASSERT_TRUE(stage.start(error)) << error;
  EncodeOutput output = stage.addOutput("viewer", config.max_queue_bytes);
  MppTestSource source(1920, 1080, 4, true);
  const bool use_dma = source.usesDma();

  const std::string rss_before = readProcStatusValue("VmRSS:");
  const int fds_before = countOpenFds();
  const int threads_before = countThreads();

  const auto start = std::chrono::steady_clock::now();
  auto next_frame = start;
  const auto end = start + std::chrono::seconds(seconds);
  uint64_t offered = 0;
  uint64_t popped = 0;
  uint64_t keyframes = 0;
  uint64_t bytes = 0;
  bool b_frames = false;
  while (std::chrono::steady_clock::now() < end) {
    const int64_t now_ns = robot_webrtc::common::monotonic_now_ns();
    if (std::chrono::steady_clock::now() >= next_frame) {
      FrameLease lease = source.acquireAndFill(offered, now_ns);
      if (lease.valid()) {
        stage.offer(lease, now_ns);
        offered++;
        lease = FrameLease();
        next_frame += std::chrono::microseconds(33333);
        if (next_frame < std::chrono::steady_clock::now() -
          std::chrono::milliseconds(200))
        {
          next_frame = std::chrono::steady_clock::now() +
            std::chrono::microseconds(33333);
        }
      }
    }
    for (;; ) {
      VideoAccessUnitPtr unit = output.queue->pop();
      if (!unit) {
        break;
      }
      popped++;
      bytes += unit->size_bytes();
      if (unit->keyframe) {
        keyframes++;
      }
      if (inspectAccessUnit(unit->data).has_b_slice) {
        b_frames = true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto drain_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while ((stage.stats().frames_encoded < offered || popped < offered ||
    source.pool().stats().slots_leased > 0) &&
    std::chrono::steady_clock::now() < drain_deadline)
  {
    for (;; ) {
      VideoAccessUnitPtr unit = output.queue->pop();
      if (!unit) {
        break;
      }
      popped++;
      bytes += unit->size_bytes();
      if (unit->keyframe) {
        keyframes++;
      }
      if (inspectAccessUnit(unit->data).has_b_slice) {
        b_frames = true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto running_stats = stage.stats();
  stage.stop();
  const auto final_stats = stage.stats();
  const std::string rss_after = readProcStatusValue("VmRSS:");
  const int fds_after = countOpenFds();
  const int threads_after = countThreads();

  EXPECT_FALSE(b_frames);
  EXPECT_EQ(final_stats.frames_dropped_input, 0u);
  EXPECT_EQ(final_stats.put_failures, 0u);
  EXPECT_EQ(final_stats.frames_encoded, offered);
  EXPECT_EQ(popped, offered);
  EXPECT_GE(keyframes, 1u);
  EXPECT_EQ(source.pool().stats().slots_leased, 0u);
  EXPECT_EQ(
    source.pool().stats().leases_released,
    source.pool().stats().leases_created);
  EXPECT_LE(fds_after, fds_before + 8);
  EXPECT_LE(threads_after, threads_before + 2);
  EXPECT_LE(parseRssKb(rss_after), parseRssKb(rss_before) + 32 * 1024);
  std::printf(
    "EncodeStage soak: seconds=%d dma=%s offered=%" PRIu64 " encoded=%" PRIu64
    " popped=%" PRIu64 " keyframes=%" PRIu64 " mbps=%.2f in_flight=%" PRIu64 "\n",
    seconds, use_dma ? "yes" : "no", offered, final_stats.frames_encoded,
    popped, keyframes,
    static_cast<double>(bytes) * 8.0 / static_cast<double>(seconds) / 1e6,
    running_stats.encoder_in_flight);
  std::printf(
    "EncodeStage soak RSS: %s -> %s\n", rss_before.c_str(), rss_after.c_str());
}
}  // namespace
