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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include <rtc/rtc.hpp>

#include "robot_webrtc/av/webrtc/media_stats.hpp"
#include "robot_webrtc/av/webrtc/rtp_sync.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
// RTCP sender-report handler for one media track. Its NTP timestamp is the
// wall-clock time of the capture timestamp that the RTP timestamp represents
// (not the send time), so video and audio tracks built from the same
// CLOCK_MONOTONIC capture instant align in the browser. The last RTP -> capture
// reference is refreshed by the session before every sendFrame().
class AvRtcpReporter : public rtc::MediaHandler
{
public:
  // Time sources are injected (manual §5): monotonic_ns drives the 1 s
  // sender-report throttle and realtime_ns gives the monotonic -> wall offset
  // used for the SR NTP timestamp.
  AvRtcpReporter(
    std::shared_ptr<rtc::RtpPacketizationConfig> config, MediaKind kind,
    MediaStatsCollector * stats, common::NowFn monotonic_ns,
    common::NowFn realtime_ns)
  : config_(std::move(config)),
    kind_(kind),
    stats_(stats),
    monotonic_ns_(std::move(monotonic_ns)),
    realtime_ns_(std::move(realtime_ns))
  {
    if (!monotonic_ns_) {
      monotonic_ns_ = common::monotonic_now_ns;
    }
    if (!realtime_ns_) {
      realtime_ns_ = common::realtime_now_ns;
    }
    wall_offset_ns_ = realtime_ns_() - monotonic_ns_();
  }

  void set_clock_reference(uint32_t rtp_timestamp, int64_t capture_mono_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reference_rtp_ = rtp_timestamp;
    reference_mono_ns_ = capture_mono_ns;
    have_reference_ = true;
  }

  void outgoing(
    rtc::message_vector & messages, const rtc::message_callback & send) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & message : messages) {
      if (!message || message->type != rtc::Message::Binary ||
        message->size() < sizeof(rtc::RtpHeader))
      {
        continue;
      }
      const auto * header =
        reinterpret_cast<const rtc::RtpHeader *>(message->data());
      if (header->ssrc() != config_->ssrc) {
        continue;
      }
      last_rtp_timestamp_ = header->timestamp();
      packet_count_++;
      octet_count_ += static_cast<uint32_t>(
        message->size() - header->getSize());
      have_rtp_ = true;
    }
    const int64_t now_ns = monotonic_ns_();
    if (!have_rtp_ || !have_reference_) {
      return;
    }
    if (last_report_ns_ != 0 && now_ns - last_report_ns_ < 1'000'000'000LL) {
      return;
    }
    last_report_ns_ = now_ns;
    try {
      const int64_t capture_mono = monotonic_ns_from_rtp_timestamp(
        last_rtp_timestamp_, reference_rtp_, reference_mono_ns_,
        config_->clockRate);
      const uint64_t ntp = ntp64_from_monotonic_ns(
        capture_mono, wall_offset_ns_);
      send(build_sender_report(ntp));
      if (stats_ != nullptr) {
        stats_->note_rtcp_sent(kind_, RtcpKind::kSr);
      }
    } catch (const std::exception &) {
      // A failed report must never propagate out of a libdatachannel callback.
    }
  }

private:
  rtc::message_ptr build_sender_report(uint64_t ntp_timestamp)
  {
    const unsigned int sr_size = rtc::RtcpSr::Size(0);
    const auto cname_length = static_cast<uint8_t>(
      std::min<size_t>(config_->cname.size(), 255));
    const auto sdes_size = rtc::RtcpSdes::Size({{cname_length}});
    rtc::message_ptr message =
      rtc::make_message(sr_size + sdes_size, rtc::Message::Control);
    auto * sr = reinterpret_cast<rtc::RtcpSr *>(message->data());
    sr->setNtpTimestamp(ntp_timestamp);
    sr->setRtpTimestamp(last_rtp_timestamp_);
    sr->setPacketCount(packet_count_);
    sr->setOctetCount(octet_count_);
    sr->preparePacket(config_->ssrc, 0);
    auto * sdes =
      reinterpret_cast<rtc::RtcpSdes *>(message->data() + sr_size);
    auto * chunk = sdes->getChunk(0);
    chunk->setSSRC(config_->ssrc);
    auto * item = chunk->getItem(0);
    item->type = 1;
    item->setText(config_->cname);
    sdes->preparePacket(1);
    return message;
  }

  std::shared_ptr<rtc::RtpPacketizationConfig> config_;
  MediaKind kind_;
  MediaStatsCollector * stats_ = nullptr;
  common::NowFn monotonic_ns_;
  common::NowFn realtime_ns_;
  std::mutex mutex_;
  int64_t wall_offset_ns_ = 0;
  bool have_reference_ = false;
  uint32_t reference_rtp_ = 0;
  int64_t reference_mono_ns_ = 0;
  bool have_rtp_ = false;
  uint32_t last_rtp_timestamp_ = 0;
  uint32_t packet_count_ = 0;
  uint32_t octet_count_ = 0;
  int64_t last_report_ns_ = 0;
};

// Counts RTP/RTCP packets and parses RTCP receiver reports for loss/jitter.
// It is placed last in the media handler chain: incoming() sees raw RTP and
// RTCP before depacketizers/responders consume them, outgoing() sees RTP
// packets after the packetizer (sender reports are counted by AvRtcpReporter).
class AvMediaStatsHandler : public rtc::MediaHandler
{
public:
  AvMediaStatsHandler(
    MediaKind kind, uint32_t clock_rate, MediaStatsCollector * stats)
  : kind_(kind), clock_rate_(clock_rate), stats_(stats)
  {
  }

  void outgoing(
    rtc::message_vector & messages,
    const rtc::message_callback &) override
  {
    if (stats_ == nullptr) {
      return;
    }
    for (const auto & message : messages) {
      if (!message || message->type != rtc::Message::Binary ||
        message->size() < sizeof(rtc::RtpHeader))
      {
        continue;
      }
      const auto * header =
        reinterpret_cast<const rtc::RtpHeader *>(message->data());
      if (header->version() == 2) {
        stats_->note_rtp_sent(kind_, message->size());
      }
    }
  }

  void incoming(
    rtc::message_vector & messages,
    const rtc::message_callback &) override
  {
    if (stats_ == nullptr) {
      return;
    }
    for (const auto & message : messages) {
      if (!message) {
        continue;
      }
      const bool is_rtp = message->type == rtc::Message::Binary &&
        message->size() >= sizeof(rtc::RtpHeader);
      if (message->type == rtc::Message::Control) {
        inspect_rtcp(message->data(), message->size());
      } else if (is_rtp) {
        const auto * header =
          reinterpret_cast<const rtc::RtpHeader *>(message->data());
        if (header->version() == 2) {
          stats_->note_rtp_received(kind_, message->size());
        }
      }
    }
  }

private:
  void inspect_rtcp(const std::byte * data, size_t size)
  {
    size_t offset = 0;
    while (offset + sizeof(rtc::RtcpHeader) <= size) {
      const auto * header =
        reinterpret_cast<const rtc::RtcpHeader *>(data + offset);
      const size_t packet_size = header->lengthInBytes();
      if (packet_size < sizeof(rtc::RtcpHeader) ||
        offset + packet_size > size)
      {
        break;
      }
      const uint8_t payload_type = header->payloadType();
      const uint8_t fmt = header->reportCount();
      RtcpKind kind = RtcpKind::kOther;
      if (payload_type == 200) {
        kind = RtcpKind::kSr;
      } else if (payload_type == 201) {
        kind = RtcpKind::kRr;
      } else if (payload_type == 205 && fmt == 1) {
        kind = RtcpKind::kNack;
      } else if (payload_type == 206 && fmt == 1) {
        kind = RtcpKind::kPli;
      } else if (payload_type == 206 && fmt == 4) {
        kind = RtcpKind::kFir;
      } else if (payload_type == 206 && fmt == 15) {
        kind = RtcpKind::kRemb;
      } else if (payload_type == 196) {
        kind = RtcpKind::kFir;
      }
      stats_->note_rtcp_received(kind_, kind);
      const bool is_sr =
        payload_type == 200 && packet_size >= rtc::RtcpSr::Size(0);
      const bool is_rr = payload_type == 201 &&
        packet_size >= rtc::RtcpRr::SizeWithReportBlocks(0);
      if (is_sr) {
        const auto * sr =
          reinterpret_cast<const rtc::RtcpSr *>(data + offset);
        inspect_report_blocks(
          header->reportCount(), [sr](int index) {
            return sr->getReportBlock(index);
          });
      } else if (is_rr) {
        const auto * rr =
          reinterpret_cast<const rtc::RtcpRr *>(data + offset);
        inspect_report_blocks(
          header->reportCount(), [rr](int index) {
            return rr->getReportBlock(index);
          });
      }
      offset += packet_size;
    }
  }

  template<typename Getter>
  void inspect_report_blocks(uint8_t count, Getter getter)
  {
    for (uint8_t i = 0; i < count; ++i) {
      const rtc::RtcpReportBlock * block = getter(i);
      if (block == nullptr) {
        continue;
      }
      const double fraction_lost =
        static_cast<double>(block->getFractionLost()) / 256.0;
      const uint32_t packets_lost = block->getPacketsLostCount();
      const double jitter_ms = clock_rate_ > 0 ?
        static_cast<double>(block->jitter()) * 1000.0 /
        static_cast<double>(clock_rate_) : 0.0;
      stats_->note_rtcp_report(
        kind_, fraction_lost, packets_lost, jitter_ms);
      break;
    }
  }

  MediaKind kind_;
  uint32_t clock_rate_;
  MediaStatsCollector * stats_ = nullptr;
};
}  // namespace robot_webrtc::av
