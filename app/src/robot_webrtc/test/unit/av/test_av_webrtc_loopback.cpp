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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rtc/rtc.hpp>

#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_bridge.hpp"
#include "robot_webrtc/av/webrtc/frame_meta.hpp"
#include "encode_test_support.hpp"

// The production AV WebRTC path over real loopback libdatachannel peers: a
// fake Annex-B encoder feeds EncodeStage, the bridge turns access units into
// RTP video + av-control frame_meta, and a browser-like peer receives them.
namespace
{
using robot_webrtc::av::AvControlCommand;
using robot_webrtc::av::AvOfferOutcome;
using robot_webrtc::av::AvWebRtcBridge;
using robot_webrtc::av::AvWebRtcBridgeConfig;
using robot_webrtc::av::AvWebRtcBridgeStatus;
using robot_webrtc::av::AudioControlPort;
using robot_webrtc::av::AudioControlRequest;
using robot_webrtc::av::AudioMediaState;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMetaRecord;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoEncoder;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::VideoEncoderStats;
using robot_webrtc::av::rtp_timestamp_from_capture_mono_ns;
using robot_webrtc::av::test::TestFrameSource;

constexpr int kWaitMs = 8000;
constexpr int kPollMs = 2;

bool has_idr(const std::vector<uint8_t> & data)
{
  for (size_t i = 0; i + 4 < data.size(); ++i) {
    bool idr = false;
    if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
      idr = (data[i + 3] & 0x1F) == 5;
    }
    if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) {
      idr = (data[i + 4] & 0x1F) == 5;
    }
    if (idr) {
      return true;
    }
  }
  return false;
}

void append_nal(
  std::vector<uint8_t> & out, uint8_t header, size_t payload_bytes,
  uint8_t fill)
{
  out.push_back(0);
  out.push_back(0);
  out.push_back(0);
  out.push_back(1);
  out.push_back(header);
  out.insert(out.end(), payload_bytes, fill);
}

class LoopbackEncoder : public VideoEncoder
{
public:
  const char * name() const override {return "loopback";}

  bool open(const VideoEncoderConfig & config, std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    opened_ = true;
    return true;
  }

  bool reconfigure(const VideoEncoderConfig & config, std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    reconfigures_++;
    keyframe_requested_ = true;
    return true;
  }

  bool putFrame(const FrameLease & lease, std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_) {
      return false;
    }
    Pending pending;
    const robot_webrtc::av::FrameMeta & meta = lease.meta();
    pending.unit.frame_id = meta.frame_id;
    pending.unit.sequence = meta.sequence;
    pending.unit.capture_ts_mono_ns = meta.capture_ts_mono_ns;
    pending.unit.ros_stamp_ns = meta.ros_stamp_ns;
    pending.unit.width = meta.width;
    pending.unit.height = meta.height;
    pending.unit.meta = meta;
    const uint64_t gop = static_cast<uint64_t>(
      std::max(1, config_.resolved_gop_frames()));
    const bool key = keyframe_requested_ || (next_index_ % gop == 0);
    next_index_++;
    keyframe_requested_ = false;
    pending.unit.keyframe = key;
    if (key) {
      append_nal(pending.unit.data, 0x67, 8, 0x42);
      append_nal(pending.unit.data, 0x68, 3, 0x43);
      append_nal(pending.unit.data, 0x65, 300, 0x44);
    } else {
      append_nal(pending.unit.data, 0x41, 200, 0x45);
    }
    pending_.push_back(std::move(pending));
    stats_.frames_submitted++;
    return true;
  }

  bool pollAccessUnit(VideoAccessUnit & out) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_ || pending_.empty()) {
      return false;
    }
    out = std::move(pending_.front().unit);
    pending_.pop_front();
    stats_.frames_encoded++;
    if (out.keyframe) {
      stats_.keyframes++;
    }
    return true;
  }

  void requestKeyframe() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    keyframe_requested_ = true;
    stats_.keyframe_requests++;
  }

  void close() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    opened_ = false;
    pending_.clear();
  }

  bool is_open() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return opened_;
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
    VideoEncoderStats copy = stats_;
    copy.in_flight = pending_.size();
    return copy;
  }

  int reconfigures() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return reconfigures_;
  }

private:
  struct Pending
  {
    VideoAccessUnit unit;
  };
  mutable std::mutex mutex_;
  VideoEncoderConfig config_;
  bool opened_ = false;
  bool keyframe_requested_ = false;
  uint64_t next_index_ = 0;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
  int reconfigures_ = 0;
  std::deque<Pending> pending_;
  VideoEncoderStats stats_;
};

struct ReceivedFrame
{
  uint32_t rtp_timestamp = 0;
  bool keyframe = false;
  std::vector<uint8_t> data;
};

class FakeAudioPort : public AudioControlPort
{
public:
  AudioMediaState audio_media_state() const override {return state;}

  bool apply_audio_control(
    const AudioControlRequest & request, std::string & error) override
  {
    apply_calls++;
    last_request = request;
    if (request.has_volume &&
      (request.volume < 0.0 || request.volume > 1.0))
    {
      error = "volume out of range";
      return false;
    }
    if (request.has_ptt_active) {state.ptt_active = request.ptt_active;}
    if (request.has_ptt_mode) {state.ptt_mode = request.ptt_mode;}
    if (request.has_mic_muted) {state.mic_muted = request.mic_muted;}
    if (request.has_speaker_muted) {state.speaker_muted = request.speaker_muted;}
    if (request.has_volume) {state.volume = request.volume;}
    error.clear();
    return true;
  }

  void release_ptt() override
  {
    release_calls++;
    state.ptt_active = false;
  }

  AudioMediaState state;
  int apply_calls = 0;
  int release_calls = 0;
  AudioControlRequest last_request;
};

class AvLoopbackTest : public ::testing::Test
{
protected:
  struct Browser
  {
    std::string session_id;
    std::string role;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::DataChannel> control;
    mutable std::mutex mutex;
    std::vector<ReceivedFrame> frames;
    std::vector<std::string> messages;
    std::string offer_sdp;
    std::atomic<bool> connected{false};
    std::atomic<bool> track_open{false};
    std::atomic<bool> control_open{false};
  };

  void SetUp() override
  {
    EncodeStageConfig stage_config;
    stage_config.enabled = true;
    stage_config.encoder.fps = 30;
    stage_config.encoder.gop_frames = 0;
    stage_config.max_pending_frames = 8;
    stage_config.max_queue_bytes = 1024 * 1024;
    auto encoder = std::make_unique<LoopbackEncoder>();
    encoder_ = encoder.get();
    stage_ = std::make_unique<EncodeStage>(stage_config, std::move(encoder));
    std::string error;
    ASSERT_TRUE(stage_->start(error)) << error;
    AvWebRtcBridgeConfig config;
    config.max_viewers = 4;
    config.max_queue_bytes = 1024 * 1024;
    config.max_track_buffer_bytes = 1024 * 1024;
    bridge_ = std::make_unique<AvWebRtcBridge>(config, stage_.get());
    bridge_->set_audio_port(&audio_port_);
    bridge_->start();
  }

  void TearDown() override
  {
    for (auto & entry : browsers_) {
      if (entry.second->pc) {
        try {
          entry.second->pc->close();
        } catch (const std::exception &) {
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    if (bridge_) {
      bridge_->close_all();
      bridge_->stop();
      bridge_.reset();
    }
    browsers_.clear();
    if (stage_) {
      stage_->stop();
      stage_.reset();
    }
  }

  std::shared_ptr<Browser> create_browser(
    const std::string & session_id, const std::string & role)
  {
    auto browser = std::make_shared<Browser>();
    browser->session_id = session_id;
    browser->role = role;
    rtc::Configuration config;
    config.bindAddress = "127.0.0.1";
    config.disableAutoNegotiation = true;
    browser->pc = std::make_shared<rtc::PeerConnection>(config);
    Browser * raw = browser.get();
    browser->pc->onLocalDescription(
      [this, raw, browser](rtc::Description description) {
        {
          std::lock_guard<std::mutex> lock(browser->mutex);
          browser->offer_sdp = std::string(description);
        }
        if (description.typeString() == "offer" && bridge_) {
          bridge_->handle_offer(browser->session_id, std::string(description), browser->role);
        }
      });
    browser->pc->onLocalCandidate(
      [this, browser](rtc::Candidate candidate) {
        if (bridge_) {
          bridge_->apply_candidate(
            browser->session_id, std::string(candidate), candidate.mid());
        }
      });
    browser->pc->onStateChange(
      [browser](rtc::PeerConnection::State state) {
        if (state == rtc::PeerConnection::State::Connected) {
          browser->connected = true;
        }
      });
    rtc::Description::Video media("0", rtc::Description::Direction::RecvOnly);
    media.addH264Codec(
      102, "profile-level-id=42e01f;packetization-mode=1;level-asymmetry-allowed=1");
    browser->track = browser->pc->addTrack(media);
    auto receive_session = std::make_shared<rtc::RtcpReceivingSession>();
    auto depacketizer = std::make_shared<rtc::H264RtpDepacketizer>(
      rtc::NalUnit::Separator::StartSequence);
    depacketizer->addToChain(receive_session);
    browser->track->setMediaHandler(depacketizer);
    browser->track->onFrame(
      [browser](rtc::binary data, rtc::FrameInfo info) {
        ReceivedFrame frame;
        frame.rtp_timestamp = info.timestamp;
        frame.data.assign(
          reinterpret_cast<const uint8_t *>(data.data()),
          reinterpret_cast<const uint8_t *>(data.data()) + data.size());
        frame.keyframe = has_idr(frame.data);
        std::lock_guard<std::mutex> lock(browser->mutex);
        browser->frames.push_back(std::move(frame));
      });
    browser->track->onOpen([browser]() {browser->track_open = true;});
    rtc::DataChannelInit init;
    init.reliability.unordered = false;
    browser->control = browser->pc->createDataChannel("av-control", init);
    browser->control->onOpen([browser]() {browser->control_open = true;});
    browser->control->onMessage(
      [browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::string>(data)) {
          std::lock_guard<std::mutex> lock(browser->mutex);
          browser->messages.push_back(std::get<rtc::string>(data));
        }
      });
    browsers_[session_id] = browser;
    browser->pc->setLocalDescription();
    (void)raw;
    return browser;
  }

  std::string create_offer_sdp()
  {
    rtc::Configuration config;
    config.bindAddress = "127.0.0.1";
    config.disableAutoNegotiation = true;
    auto pc = std::make_shared<rtc::PeerConnection>(config);
    std::mutex mutex;
    std::string sdp;
    pc->onLocalDescription(
      [&mutex, &sdp](rtc::Description description) {
        if (description.typeString() == "offer") {
          std::lock_guard<std::mutex> lock(mutex);
          sdp = std::string(description);
        }
      });
    rtc::Description::Video media("0", rtc::Description::Direction::RecvOnly);
    media.addH264Codec(
      102, "profile-level-id=42e01f;packetization-mode=1;level-asymmetry-allowed=1");
    const auto track = pc->addTrack(media);
    (void)track;
    pc->setLocalDescription();
    for (int i = 0; i < 500; ++i) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!sdp.empty()) {
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    try {
      pc->close();
    } catch (const std::exception &) {
    }
    return sdp;
  }

  void pump()
  {
    if (!bridge_) {
      return;
    }
    std::string type;
    robot_webrtc::common::SignalingRelay relay;
    while (bridge_->poll_relay(type, relay)) {
      const auto it = browsers_.find(relay.session_id);
      if (it == browsers_.end()) {
        continue;
      }
      auto browser = it->second;
      try {
        if (type == "answer") {
          browser->pc->setRemoteDescription(rtc::Description(relay.sdp, "answer"));
        } else if (type == "candidate") {
          if (relay.mid.empty()) {
            browser->pc->addRemoteCandidate(rtc::Candidate(relay.candidate));
          } else {
            browser->pc->addRemoteCandidate(
              rtc::Candidate(relay.candidate, relay.mid));
          }
        }
      } catch (const std::exception &) {
      }
    }
    bridge_->poll();
  }

  template<typename Predicate>
  bool wait_for(Predicate predicate, int timeout_ms = kWaitMs)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      pump();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
    }
    pump();
    return predicate();
  }

  bool connect(const std::shared_ptr<Browser> & browser)
  {
    return wait_for(
      [&browser]() {
        return browser->connected && browser->track_open &&
        browser->control_open;
      }) &&
           wait_for(
      [this, &browser]() {
        const auto status = bridge_->status();
        for (const auto & viewer : status.session.viewer_list) {
          if (viewer.session_id == browser->session_id &&
          viewer.track_open && viewer.control_open)
          {
            return true;
          }
        }
        return false;
      });
  }

  void feed_frame()
  {
    const int64_t capture_ts = next_capture_ts_;
    next_capture_ts_ += 33'333'333LL;
    capture_times_.push_back(capture_ts);
    FrameLease lease = source_.acquire(capture_ts);
    stage_->offer(lease, capture_ts);
  }

  size_t frame_count(const std::shared_ptr<Browser> & browser)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->frames.size();
  }

  std::vector<ReceivedFrame> frames(const std::shared_ptr<Browser> & browser)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->frames;
  }

  bool has_message(
    const std::shared_ptr<Browser> & browser, const std::string & needle)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    for (const std::string & message : browser->messages) {
      if (message.find(needle) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

  size_t message_count(const std::shared_ptr<Browser> & browser)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->messages.size();
  }

  std::string message_at(
    const std::shared_ptr<Browser> & browser, size_t index)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->messages.at(index);
  }

  void send_control(
    const std::shared_ptr<Browser> & browser, const std::string & payload)
  {
    ASSERT_TRUE(browser->control->send(payload)) << payload;
  }

  template<typename Predicate>
  bool wait_with_frames(Predicate predicate, int timeout_ms = kWaitMs)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms);
    auto last_feed = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < deadline) {
      pump();
      if (predicate()) {
        return true;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now - last_feed >= std::chrono::milliseconds(8)) {
        last_feed = now;
        feed_frame();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
    }
    pump();
    return predicate();
  }

  bool wait_frames(
    const std::shared_ptr<Browser> & browser, size_t count, int timeout_ms = kWaitMs)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms);
    auto last_feed = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < deadline) {
      pump();
      if (frame_count(browser) >= count) {
        return true;
      }
      if (browser->track_open) {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_feed >= std::chrono::milliseconds(8)) {
          last_feed = now;
          feed_frame();
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
    }
    pump();
    return frame_count(browser) >= count;
  }

  FakeAudioPort audio_port_;
  TestFrameSource source_;
  LoopbackEncoder * encoder_ = nullptr;
  std::unique_ptr<EncodeStage> stage_;
  std::unique_ptr<AvWebRtcBridge> bridge_;
  std::map<std::string, std::shared_ptr<Browser>> browsers_;
  int64_t next_capture_ts_ = 10'000'000'000LL;
  std::vector<int64_t> capture_times_;
};

TEST_F(AvLoopbackTest, StreamsH264WithSofDerivedRtpAndFrameMeta)
{
  auto browser = create_browser("browser-1", "operator");
  ASSERT_TRUE(connect(browser));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(browser, "\"type\":\"media_state\"");
      })) << message_at(browser, 0);
  const std::string media_state = message_at(browser, 0);
  EXPECT_NE(media_state.find("\"max_viewers\":4"), std::string::npos);

  ASSERT_TRUE(wait_frames(browser, 1));
  const std::vector<ReceivedFrame> received = frames(browser);
  ASSERT_FALSE(received.empty());
  EXPECT_TRUE(received.front().keyframe);
  ASSERT_FALSE(capture_times_.empty());
  const uint32_t expected_rtp =
    rtp_timestamp_from_capture_mono_ns(capture_times_.front());
  EXPECT_EQ(received.front().rtp_timestamp, expected_rtp);

  const std::string capture_text =
    "\"capture_ts_mono_ns\":" + std::to_string(capture_times_.front());
  const std::string rtp_text =
    "\"rtp_timestamp\":" + std::to_string(expected_rtp);
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(browser, "\"type\":\"frame_meta\"") &&
        has_message(browser, capture_text) &&
        has_message(browser, rtp_text);
      }));
  EXPECT_GE(bridge_->status().frame_meta_buffer_size, 1u);
  FrameMetaRecord found;
  EXPECT_TRUE(
    bridge_->frame_meta_ring().find_by_rtp_timestamp(expected_rtp, found));
  EXPECT_EQ(found.capture_ts_mono_ns, capture_times_.front());
  EXPECT_TRUE(found.keyframe);
}

TEST_F(AvLoopbackTest, KeyframeRequestsPliAndRoleGatedMediaConfig)
{
  auto operator_browser = create_browser("op-1", "operator");
  ASSERT_TRUE(connect(operator_browser));
  auto viewer_browser = create_browser("view-1", "viewer");
  ASSERT_TRUE(connect(viewer_browser));
  ASSERT_TRUE(wait_frames(operator_browser, 1));
  ASSERT_TRUE(wait_frames(viewer_browser, 1));

  const uint64_t keyframes_before = bridge_->status().session.keyframes_sent;
  send_control(operator_browser, "{\"type\":\"keyframe_request\"}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(operator_browser, "\"type\":\"keyframe_ack\"") &&
        has_message(operator_browser, "\"ok\":true");
      }));
  ASSERT_TRUE(
    wait_with_frames(
      [&]() {
        return bridge_->status().session.keyframes_sent > keyframes_before;
      })) << bridge_->status().session.keyframes_sent;

  const uint64_t pli_before = bridge_->status().session.pli_requests;
  ASSERT_TRUE(operator_browser->track->requestKeyframe());
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().session.pli_requests > pli_before;
      }));
  const uint64_t keyframes_after_pli =
    bridge_->status().session.keyframes_sent;
  ASSERT_TRUE(
    wait_with_frames(
      [&]() {
        return bridge_->status().session.keyframes_sent > keyframes_after_pli;
      }));

  const size_t messages_before = message_count(viewer_browser);
  send_control(
    viewer_browser,
    "{\"type\":\"media_config\",\"width\":640,\"height\":360,\"fps\":20,\"bitrate\":1500000}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        for (size_t i = messages_before;
        i < message_count(viewer_browser); ++i)
        {
          const std::string message = message_at(viewer_browser, i);
          if (message.find("media_config_ack") != std::string::npos &&
          message.find("\"ok\":false") != std::string::npos &&
          message.find("forbidden") != std::string::npos)
          {
            return true;
          }
        }
        return false;
      }));

  auto wait_for_ack = [this, &operator_browser](
    size_t from, const std::string & needle) {
      return wait_for(
        [&]() {
          for (size_t i = from; i < message_count(operator_browser); ++i) {
            const std::string message = message_at(operator_browser, i);
            if (message.find("media_config_ack") != std::string::npos &&
            message.find(needle) != std::string::npos)
            {
              return true;
            }
          }
          return false;
        });
    };
  const size_t geometry_before = message_count(operator_browser);
  send_control(
    operator_browser,
    "{\"type\":\"media_config\",\"width\":640,\"height\":360,\"fps\":20,\"bitrate\":1500000}");
  ASSERT_TRUE(
    wait_for_ack(geometry_before, "resolution_change_unsupported"));
  const size_t operator_messages_before = message_count(operator_browser);
  send_control(
    operator_browser,
    "{\"type\":\"media_config\",\"fps\":20,\"bitrate\":1500000}");
  ASSERT_TRUE(wait_for_ack(operator_messages_before, "\"ok\":true"));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return stage_->status().stats.reconfigures >= 1;
      }));
  EXPECT_EQ(stage_->status().config.fps, 20);
  EXPECT_EQ(stage_->status().config.bitrate_bps, 1'500'000);
  EXPECT_GE(bridge_->status().media_configs_accepted, 1u);
  EXPECT_GE(bridge_->status().media_configs_rejected, 2u);
}

TEST_F(AvLoopbackTest, FifthViewerIsRejectedAndSingleDisconnectKeepsEncoderRunning)
{
  auto browser = create_browser("browser-1", "viewer");
  ASSERT_TRUE(connect(browser));
  const std::string offer_sdp = [&]() {
      std::lock_guard<std::mutex> lock(browser->mutex);
      return browser->offer_sdp;
    }();
  ASSERT_FALSE(offer_sdp.empty());
  EXPECT_EQ(
    bridge_->handle_offer("v2", offer_sdp, "viewer"),
    AvOfferOutcome::kAccepted);
  EXPECT_EQ(
    bridge_->handle_offer("v3", offer_sdp, "viewer"),
    AvOfferOutcome::kAccepted);
  EXPECT_EQ(
    bridge_->handle_offer("v4", offer_sdp, "viewer"),
    AvOfferOutcome::kAccepted);
  EXPECT_EQ(
    bridge_->handle_offer("v5", offer_sdp, "viewer"),
    AvOfferOutcome::kBusy);
  EXPECT_EQ(bridge_->viewer_count(), 4u);
  EXPECT_EQ(bridge_->status().session.offers_rejected_busy, 1u);
  bridge_->close_session("v2", "test");
  bridge_->close_session("v3", "test");
  bridge_->close_session("v4", "test");
  EXPECT_EQ(bridge_->viewer_count(), 1u);

  ASSERT_TRUE(wait_frames(browser, 1));
  const uint64_t encoded_before =
    stage_->status().stats.frames_encoded;
  browser->pc->close();
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->viewer_count() == 0;
      })) << bridge_->viewer_count();
  feed_frame();
  feed_frame();
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return stage_->status().stats.frames_encoded > encoded_before;
      }));
  const auto encode_status = stage_->status();
  ASSERT_EQ(encode_status.stats.outputs.size(), 1u);
  EXPECT_EQ(encode_status.stats.outputs.front().name, "meta");
  EXPECT_TRUE(stage_->running());
  EXPECT_GE(bridge_->status().frame_meta_records, 1u);
}

TEST_F(AvLoopbackTest, IceRestartIsUnsupportedAndFullRebuildRecoversWithIdr)
{
  auto first = create_browser("browser-1", "operator");
  ASSERT_TRUE(connect(first));
  ASSERT_TRUE(wait_frames(first, 1));
  const std::string offer_sdp = [&]() {
      std::lock_guard<std::mutex> lock(first->mutex);
      return first->offer_sdp;
    }();
  EXPECT_EQ(
    bridge_->handle_offer("browser-1", offer_sdp, "operator", true),
    AvOfferOutcome::kIceRestartUnsupported);
  EXPECT_EQ(bridge_->viewer_count(), 1u);
  EXPECT_GE(bridge_->status().session.ice_restart_requests, 1u);
  EXPECT_GE(bridge_->status().session.ice_restart_fallbacks, 1u);

  // The browser reacts to ice_restart_result by building a fresh
  // PeerConnection and sending a normal offer for the same session.
  auto rebuilt = create_browser("browser-1", "operator");
  ASSERT_TRUE(connect(rebuilt));
  EXPECT_EQ(bridge_->viewer_count(), 1u);
  EXPECT_GE(bridge_->status().session.reconnects, 1u);
  ASSERT_TRUE(wait_frames(rebuilt, 1));
  const std::vector<ReceivedFrame> frames = this->frames(rebuilt);
  ASSERT_FALSE(frames.empty());
  EXPECT_TRUE(frames.front().keyframe);
}
TEST_F(AvLoopbackTest, AudioControlIsRoleGatedAndCarriedInMediaState)
{
  audio_port_.state.enabled = true;
  audio_port_.state.available = true;
  audio_port_.state.volume = 1.0;
  auto operator_browser = create_browser("op-audio", "operator");
  ASSERT_TRUE(connect(operator_browser));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(operator_browser, "\"type\":\"media_state\"");
      }));
  EXPECT_TRUE(
    has_message(operator_browser, "\"audio\":{\"enabled\":true,"));
  send_control(
    operator_browser,
    "{\"type\":\"audio_control\",\"ptt\":true,\"volume\":0.4}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(
          operator_browser, "\"type\":\"audio_control_ack\"");
      }));
  EXPECT_TRUE(has_message(operator_browser, "\"ok\":true"));
  EXPECT_EQ(audio_port_.apply_calls, 1);
  EXPECT_TRUE(audio_port_.last_request.has_ptt_active);
  EXPECT_TRUE(audio_port_.last_request.ptt_active);
  EXPECT_TRUE(audio_port_.last_request.has_volume);
  EXPECT_DOUBLE_EQ(audio_port_.last_request.volume, 0.4);
  EXPECT_GE(bridge_->status().audio_controls_accepted, 1u);

  auto viewer_browser = create_browser("view-audio", "viewer");
  ASSERT_TRUE(connect(viewer_browser));
  send_control(
    viewer_browser,
    "{\"type\":\"audio_control\",\"mic_muted\":true}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(
          viewer_browser, "\"error\":\"forbidden\"");
      }));
  EXPECT_EQ(audio_port_.apply_calls, 1);
  EXPECT_GE(bridge_->status().audio_controls_rejected, 1u);

  // A secondary viewer closing must not release the operator's held PTT.
  bridge_->close_session("view-audio", "test");
  bridge_->poll();
  EXPECT_EQ(audio_port_.release_calls, 0);
  EXPECT_TRUE(audio_port_.state.ptt_active);
  // Closing the PTT holder session must release it (no latched push-to-talk).
  bridge_->close_session("op-audio", "test");
  EXPECT_GE(audio_port_.release_calls, 1);
  EXPECT_FALSE(audio_port_.state.ptt_active);
}
}  // namespace
