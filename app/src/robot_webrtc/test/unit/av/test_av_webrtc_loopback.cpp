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
#include "robot_webrtc/av/encode/video_scaler.hpp"
#include "robot_webrtc/av/webrtc/av_control_protocol.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_bridge.hpp"
#include "robot_webrtc/av/webrtc/frame_meta.hpp"
#include "robot_webrtc/av/webrtc/rtp_sync.hpp"
#include "robot_webrtc/common/json/json_object.hpp"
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
using robot_webrtc::av::AudioPacketPort;
using robot_webrtc::av::EncodedAudioPacket;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMetaRecord;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoEncoder;
using robot_webrtc::av::VideoScalerConfig;
using robot_webrtc::av::make_nv12_video_scaler;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::VideoEncoderStats;
using robot_webrtc::av::audio_rtp_timestamp_from_capture_mono_ns;
using robot_webrtc::av::rtp_timestamp_from_capture_mono_ns;
using robot_webrtc::av::test::TestFrameSource;
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;

bool child_object(const JsonObject & parent, const char * key, JsonObject & out)
{
  JsonValue value;
  if (!parent.get(key, value) || !value.is_object()) {
    return false;
  }
  std::string error;
  return out.parse(value.text.data(), value.text.size(), error);
}

double number_field(const JsonObject & object, const char * key)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_number()) {
    return -1.0;
  }
  return value.number;
}

bool bool_field(const JsonObject & object, const char * key, bool & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_bool()) {
    return false;
  }
  out = value.boolean;
  return true;
}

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
    if (config.width > 0 && config.height > 0) {
      width_ = static_cast<uint32_t>(config.width);
      height_ = static_cast<uint32_t>(config.height);
    }
    opened_ = true;
    return true;
  }

  bool reconfigure(const VideoEncoderConfig & config, std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    if (config.width > 0 && config.height > 0) {
      width_ = static_cast<uint32_t>(config.width);
      height_ = static_cast<uint32_t>(config.height);
    }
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
    if (width_ == 0 || height_ == 0) {
      width_ = meta.width;
      height_ = meta.height;
    }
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

struct ReceivedAudio
{
  uint32_t rtp_timestamp = 0;
  std::vector<uint8_t> data;
};

class FakeAudioPort : public AudioControlPort, public AudioPacketPort
{
public:
  AudioMediaState audio_media_state() const override
  {
    std::lock_guard<std::mutex> lock(mutex);
    return state;
  }

  bool apply_audio_control(
    const AudioControlRequest & request, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(mutex);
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
    std::lock_guard<std::mutex> lock(mutex);
    release_calls++;
    state.ptt_active = false;
  }

  bool take_encoded_packet(EncodedAudioPacket & out) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (tx_packets.empty()) {
      return false;
    }
    out = std::move(tx_packets.front());
    tx_packets.pop_front();
    return true;
  }

  void push_remote_packet(const uint8_t * data, size_t size) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    remote_packets.emplace_back(data, data + size);
  }

  void queue_tx_packet(
    int64_t capture_ts_ns, int64_t encoded_ts_ns, std::vector<uint8_t> data)
  {
    std::lock_guard<std::mutex> lock(mutex);
    EncodedAudioPacket packet;
    packet.data = std::move(data);
    packet.capture_ts_mono_ns = capture_ts_ns;
    packet.encoded_ts_mono_ns = encoded_ts_ns;
    packet.sequence = ++tx_sequence;
    tx_packets.push_back(std::move(packet));
  }

  size_t remote_count()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return remote_packets.size();
  }

  std::vector<std::vector<uint8_t>> remote_packets_copy()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return remote_packets;
  }

  AudioMediaState state;
  int apply_calls = 0;
  int release_calls = 0;
  AudioControlRequest last_request;
  std::deque<EncodedAudioPacket> tx_packets;
  std::vector<std::vector<uint8_t>> remote_packets;
  uint64_t tx_sequence = 0;
  mutable std::mutex mutex;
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
    std::shared_ptr<rtc::DataChannel> perception;
    std::shared_ptr<rtc::Track> audio_track;
    std::shared_ptr<rtc::RtcpReceivingSession> audio_receive_session;
    mutable std::mutex mutex;
    std::vector<ReceivedFrame> frames;
    std::vector<ReceivedAudio> audio_frames;
    std::vector<std::string> messages;
    std::vector<std::vector<uint8_t>> perception_messages;
    std::string offer_sdp;
    std::atomic<bool> connected{false};
    std::atomic<bool> track_open{false};
    std::atomic<bool> control_open{false};
    std::atomic<bool> perception_open{false};
    std::atomic<bool> audio_track_open{false};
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
    VideoScalerConfig scaler_config;
    scaler_config.prefer_hardware = false;
    scaler_config.now_fn = [this]() {return fake_now_ns_.load();};
    std::string scaler_error;
    auto scaler = make_nv12_video_scaler(scaler_config, scaler_error);
    ASSERT_TRUE(scaler) << scaler_error;
    stage_ = std::make_unique<EncodeStage>(
      stage_config, std::move(encoder),
      [this]() {return fake_now_ns_.load();}, std::move(scaler));
    std::string error;
    ASSERT_TRUE(stage_->start(error)) << error;
    AvWebRtcBridgeConfig config;
    config.max_viewers = 4;
    config.max_queue_bytes = 1024 * 1024;
    config.max_track_buffer_bytes = 1024 * 1024;
    config.now_fn = [this]() {return fake_now_ns_.load();};
    bridge_ = std::make_unique<AvWebRtcBridge>(config, stage_.get());
    bridge_->set_audio_port(&audio_port_);
    bridge_->set_audio_packet_port(&audio_port_);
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
    const std::string & session_id, const std::string & role,
    bool with_audio = false, bool browser_sends_audio = false)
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
    if (with_audio) {
      const uint32_t audio_ssrc =
        static_cast<uint32_t>(4000 + browsers_.size() + 1);
      const std::string audio_cname =
        "browser_audio_" + std::to_string(audio_ssrc);
      rtc::Description::Audio audio_media(
        "1", browser_sends_audio ?
        rtc::Description::Direction::SendRecv :
        rtc::Description::Direction::RecvOnly);
      audio_media.addOpusCodec(111);
      if (browser_sends_audio) {
        audio_media.addSSRC(
          audio_ssrc, audio_cname, "mic_" + session_id, audio_cname);
      }
      browser->audio_track = browser->pc->addTrack(audio_media);
      std::shared_ptr<rtc::MediaHandler> chain;
      if (browser_sends_audio) {
        auto audio_rtp_config =
          std::make_shared<rtc::RtpPacketizationConfig>(
          audio_ssrc, audio_cname, 111, 48'000);
        auto packetizer =
          std::make_shared<rtc::OpusRtpPacketizer>(audio_rtp_config);
        chain = packetizer;
      }
      auto audio_receive_session =
        std::make_shared<rtc::RtcpReceivingSession>();
      auto depacketizer =
        std::make_shared<rtc::OpusRtpDepacketizer>(48'000);
      if (chain) {
        chain->addToChain(depacketizer);
      } else {
        chain = depacketizer;
      }
      depacketizer->addToChain(audio_receive_session);
      browser->audio_track->setMediaHandler(chain);
      browser->audio_receive_session = audio_receive_session;
      browser->audio_track->onFrame(
        [browser](rtc::binary data, rtc::FrameInfo info) {
          ReceivedAudio audio;
          audio.rtp_timestamp = info.timestamp;
          audio.data.assign(
            reinterpret_cast<const uint8_t *>(data.data()),
            reinterpret_cast<const uint8_t *>(data.data()) + data.size());
          std::lock_guard<std::mutex> lock(browser->mutex);
          browser->audio_frames.push_back(std::move(audio));
        });
      browser->audio_track->onOpen(
        [browser]() {browser->audio_track_open = true;});
    }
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
    rtc::DataChannelInit perception_init;
    perception_init.reliability.unordered = true;
    perception_init.reliability.maxRetransmits = 0;
    browser->perception =
      browser->pc->createDataChannel("av-perception", perception_init);
    browser->perception->onOpen([browser]() {browser->perception_open = true;});
    browser->perception->onMessage(
      [browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::binary>(data)) {
          const rtc::binary & payload = std::get<rtc::binary>(data);
          std::lock_guard<std::mutex> lock(browser->mutex);
          browser->perception_messages.emplace_back(
            reinterpret_cast<const uint8_t *>(payload.data()),
            reinterpret_cast<const uint8_t *>(payload.data()) + payload.size());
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
        browser->control_open && browser->perception_open &&
        (!browser->audio_track || browser->audio_track_open);
      }) &&
           wait_for(
      [this, &browser]() {
        const auto status = bridge_->status();
        for (const auto & viewer : status.session.viewer_list) {
          if (viewer.session_id == browser->session_id &&
          viewer.track_open && viewer.control_open &&
          viewer.perception_open &&
          (!browser->audio_track || viewer.audio_track_open))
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

  size_t audio_frame_count(const std::shared_ptr<Browser> & browser)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->audio_frames.size();
  }

  std::vector<ReceivedAudio> audio_frames(
    const std::shared_ptr<Browser> & browser)
  {
    std::lock_guard<std::mutex> lock(browser->mutex);
    return browser->audio_frames;
  }

  void send_audio_frame(
    const std::shared_ptr<Browser> & browser, int64_t capture_ts_ns,
    const std::vector<uint8_t> & payload)
  {
    ASSERT_TRUE(browser->audio_track);
    const uint32_t rtp =
      robot_webrtc::av::audio_rtp_timestamp_from_capture_mono_ns(
      capture_ts_ns);
    browser->audio_track->sendFrame(
      reinterpret_cast<const std::byte *>(payload.data()),
      payload.size(), rtc::FrameInfo(rtp));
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

  void set_fake_now_ns(int64_t value)
  {
    fake_now_ns_.store(value);
  }

  int64_t fake_now_ns() const
  {
    return fake_now_ns_.load();
  }

  // Advances the injected clock in poll-sized steps so the adaptive
  // controller sees its 2 s windows and cooldowns in near-real-time order.
  void advance_time_ms(int64_t total_ms, int64_t step_ms = 100)
  {
    for (int64_t elapsed = 0; elapsed < total_ms; elapsed += step_ms) {
      fake_now_ns_.fetch_add(step_ms * 1'000'000LL);
      pump();
      std::this_thread::yield();
    }
  }

  FakeAudioPort audio_port_;
  std::atomic<int64_t> fake_now_ns_{1'000'000'000'000LL};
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
  ASSERT_TRUE(wait_for_ack(geometry_before, "\"ok\":true"));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        const auto config = stage_->status().config;
        return config.width == 640 && config.height == 360 &&
        config.fps == 20 && config.bitrate_bps == 1'500'000;
      }));
  ASSERT_TRUE(
    wait_with_frames(
      [&]() {
        return has_message(operator_browser, "\"width\":640");
      }));
  const size_t operator_messages_before = message_count(operator_browser);
  send_control(
    operator_browser,
    "{\"type\":\"media_config\",\"fps\":20,\"bitrate\":1500000}");
  ASSERT_TRUE(wait_for_ack(operator_messages_before, "\"ok\":true"));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return stage_->status().stats.reconfigures >= 2;
      }));
  EXPECT_EQ(stage_->status().config.width, 640);
  EXPECT_EQ(stage_->status().config.height, 360);
  EXPECT_EQ(stage_->status().config.fps, 20);
  EXPECT_EQ(stage_->status().config.bitrate_bps, 1'500'000);
  EXPECT_GE(bridge_->status().media_configs_accepted, 2u);
  EXPECT_GE(bridge_->status().media_configs_rejected, 1u);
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

TEST_F(AvLoopbackTest, AudioTrackRoundTripsAndPttGatesBrowserMicrophone)
{
  audio_port_.state.enabled = true;
  audio_port_.state.available = true;
  audio_port_.state.ptt_mode = true;
  audio_port_.state.ptt_active = false;
  auto operator_browser = create_browser("op-a", "operator", true, true);
  ASSERT_TRUE(connect(operator_browser));

  const int64_t audio_capture = 5'000'000'000LL;
  audio_port_.queue_tx_packet(
    audio_capture, audio_capture + 13'000'000LL, {1, 2, 3, 4, 5});
  audio_port_.queue_tx_packet(
    audio_capture + 20'000'000LL, audio_capture + 33'000'000LL, {6, 7, 8});
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return audio_frame_count(operator_browser) >= 2;
      })) << audio_frame_count(operator_browser);
  const std::vector<ReceivedAudio> audio =
    audio_frames(operator_browser);
  ASSERT_EQ(audio.size(), 2u);
  EXPECT_EQ(
    audio[0].rtp_timestamp,
    audio_rtp_timestamp_from_capture_mono_ns(audio_capture));
  EXPECT_EQ(
    audio[1].rtp_timestamp,
    audio_rtp_timestamp_from_capture_mono_ns(audio_capture + 20'000'000LL));
  EXPECT_EQ(audio[0].data, std::vector<uint8_t>({1, 2, 3, 4, 5}));
  EXPECT_EQ(bridge_->status().session.audio_tracks_open, 1u);
  EXPECT_GE(bridge_->status().audio_packets_sent, 2u);
  EXPECT_GE(bridge_->status().audio_bytes_sent, 8u);

  // Browser microphone audio sent before PTT is held is dropped; the next
  // packet after PTT is accepted, which also proves the earlier one was not
  // merely delayed (RTP arrives in order on the same track).
  send_audio_frame(operator_browser, 6'000'000'000LL, {9, 9});
  send_control(operator_browser, "{\"type\":\"audio_control\",\"ptt\":true}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(operator_browser, "\"type\":\"audio_control_ack\"");
      }));
  send_audio_frame(operator_browser, 6'020'000'000LL, {9, 8});
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return audio_port_.remote_count() >= 1;
      }));
  const auto remote = audio_port_.remote_packets_copy();
  ASSERT_EQ(remote.size(), 1u);
  EXPECT_EQ(remote.front(), std::vector<uint8_t>({9, 8}));
  EXPECT_GE(bridge_->status().audio_packets_received, 1u);

  const size_t messages_before = message_count(operator_browser);
  send_control(operator_browser, "{\"type\":\"audio_control\",\"ptt\":false}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        for (size_t i = messages_before;
        i < message_count(operator_browser); ++i)
        {
          const std::string & message = message_at(operator_browser, i);
          if (message.find("audio_control_ack") != std::string::npos &&
          message.find("\"ok\":true") != std::string::npos)
          {
            return true;
          }
        }
        return false;
      }));
  send_audio_frame(operator_browser, 6'040'000'000LL, {7, 7});
  // Wait for a positive control-channel round trip as a barrier, then check
  // that the released-PTT audio did not reach the robot.
  const size_t pongs_before = bridge_->status().session.pongs_sent;
  send_control(operator_browser, "{\"type\":\"ping\",\"t0\":1.0}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().session.pongs_sent > pongs_before;
      }));
  EXPECT_EQ(audio_port_.remote_count(), 1u);
}

TEST_F(AvLoopbackTest, PingPongReportsRobotMonotonicTime)
{
  auto browser = create_browser("op-ping", "operator");
  ASSERT_TRUE(connect(browser));
  send_control(browser, "{\"type\":\"ping\",\"t0\":42.5}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return has_message(browser, "\"type\":\"pong\"");
      }));
  std::string pong;
  for (const std::string & message : [&]() {
      std::lock_guard<std::mutex> lock(browser->mutex);
      return browser->messages;
    } ())
  {
    if (message.find("\"type\":\"pong\"") != std::string::npos) {
      pong = message;
      break;
    }
  }
  JsonObject object;
  std::string error;
  ASSERT_TRUE(object.parse(pong.data(), pong.size(), error)) << pong;
  EXPECT_DOUBLE_EQ(number_field(object, "t0"), 42.5);
  EXPECT_NEAR(
    number_field(object, "t1"),
    static_cast<double>(fake_now_ns()) / 1'000'000.0, 0.001);
  EXPECT_GE(bridge_->status().session.ping_requests, 1u);
  EXPECT_GE(bridge_->status().session.pongs_sent, 1u);
}

TEST_F(AvLoopbackTest, MediaStatsBroadcastsAllSectionsAtOneHz)
{
  audio_port_.state.enabled = true;
  audio_port_.state.available = true;
  audio_port_.state.ptt_mode = true;
  auto browser = create_browser("op-stats", "operator", true, false);
  ASSERT_TRUE(connect(browser));
  ASSERT_TRUE(wait_frames(browser, 1));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().quality_controller_enabled;
      }));
  send_control(
    browser,
    "{\"type\":\"e2e_report\",\"jitterBuffer\":10,\"decode\":5,"
    "\"videoBuffer\":20,\"totalPlayback\":35,\"rtt\":30,"
    "\"packetLoss\":0.01,\"fps\":30,\"framesDecoded\":100,"
    "\"framesDropped\":2,\"reportCount\":7,"
    "\"clockOffset\":123.4,\"clockOffsetUncertainty\":0.8,"
    "\"clockOffsetSamples\":10,"
    "\"e2eMs\":88.5,\"e2eSamples\":[80.5,88.5,95.25],"
    "\"audio\":{\"e2e\":185.0,\"jitterBuffer\":60,\"decode\":12.5,"
    "\"playout\":20,\"fps\":50,\"packetsReceived\":500,"
    "\"packetsLost\":1}}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 1;
      }));
  // A duplicate reportCount is ignored (same count as the first report).
  const size_t pongs_before_duplicate = bridge_->status().session.pongs_sent;
  send_control(
    browser,
    "{\"type\":\"e2e_report\",\"rtt\":999,\"reportCount\":7}");
  send_control(browser, "{\"type\":\"ping\",\"t0\":2.0}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().session.pongs_sent > pongs_before_duplicate;
      }));
  EXPECT_EQ(bridge_->status().e2e_reports_primary, 1u);
  // A later report with only the latest-value e2eMs (no new e2eSamples) must
  // not re-timestamp or double-count the old value as a fresh observation.
  send_control(
    browser,
    "{\"type\":\"e2e_report\",\"jitterBuffer\":10,\"decode\":5,"
    "\"videoBuffer\":20,\"totalPlayback\":35,\"rtt\":30,"
    "\"packetLoss\":0.01,\"fps\":30,\"framesDecoded\":100,"
    "\"framesDropped\":2,\"reportCount\":8,\"e2eMs\":999.0,"
    "\"clockOffset\":123.4,\"clockOffsetUncertainty\":0.8,"
    "\"clockOffsetSamples\":10,"
    "\"audio\":{\"e2e\":185.0,\"jitterBuffer\":60,\"decode\":12.5,"
    "\"playout\":20,\"fps\":50,\"packetsReceived\":500,"
    "\"packetsLost\":1}}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 2;
      }));
  const auto before_audio = bridge_->media_stats();
  ASSERT_TRUE(before_audio.browser_e2e.valid);
  EXPECT_EQ(before_audio.browser_e2e.e2e.count, 3u);
  EXPECT_NEAR(before_audio.browser_e2e.e2e.p95_ms, 95.25, 1e-6);

  const int64_t now = fake_now_ns();
  audio_port_.queue_tx_packet(now - 20'000'000LL, now - 5'000'000LL, {1, 2, 3});
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return audio_frame_count(browser) >= 1;
      }));

  advance_time_ms(1'100, 100);
  std::string stats_message;
  ASSERT_TRUE(
    wait_for(
      [&]() {
        for (const std::string & message : [&]() {
        std::lock_guard<std::mutex> lock(browser->mutex);
        return browser->messages;
      } ())
        {
          if (message.find("\"type\":\"media_stats\"") != std::string::npos) {
            stats_message = message;
            return true;
          }
        }
        return false;
      })) << "no media_stats message";
  JsonObject root;
  std::string error;
  ASSERT_TRUE(root.parse(stats_message.data(), stats_message.size(), error))
    << error << " " << stats_message;
  EXPECT_EQ(number_field(root, "window_ms"), 5000.0);
  EXPECT_GE(number_field(root, "seq"), 1.0);

  JsonObject quality;
  ASSERT_TRUE(child_object(root, "quality", quality));
  bool quality_valid = false;
  ASSERT_TRUE(bool_field(quality, "valid", quality_valid));
  EXPECT_TRUE(quality_valid);
  EXPECT_GE(number_field(quality, "level"), 0.0);

  JsonObject video;
  ASSERT_TRUE(child_object(root, "video", video));
  JsonObject video_stages;
  ASSERT_TRUE(child_object(video, "stages_ms", video_stages));
  JsonObject encode;
  ASSERT_TRUE(child_object(video_stages, "encode", encode));
  EXPECT_GE(number_field(encode, "count"), 1.0);
  JsonObject encode_to_send;
  ASSERT_TRUE(child_object(video_stages, "encode_to_send", encode_to_send));
  EXPECT_GE(number_field(encode_to_send, "count"), 1.0);
  JsonObject capture_to_eis;
  ASSERT_TRUE(child_object(video_stages, "capture_to_eis", capture_to_eis));
  EXPECT_GE(number_field(capture_to_eis, "count"), 0.0);
  JsonObject send_queue;
  ASSERT_TRUE(child_object(video_stages, "send_queue", send_queue));
  EXPECT_GE(number_field(send_queue, "count"), 1.0);
  JsonObject send;
  ASSERT_TRUE(child_object(video_stages, "send", send));
  EXPECT_GE(number_field(send, "count"), 1.0);
  JsonValue frames;
  ASSERT_TRUE(root.get("frames", frames));
  EXPECT_EQ(frames.text.front(), '[');
  EXPECT_NE(frames.text.find("\"id\":"), std::string::npos);

  JsonObject audio;
  ASSERT_TRUE(child_object(root, "audio", audio));
  JsonObject audio_stages;
  ASSERT_TRUE(child_object(audio, "stages_ms", audio_stages));
  JsonObject audio_capture;
  ASSERT_TRUE(child_object(audio_stages, "capture_to_encode", audio_capture));
  EXPECT_GE(number_field(audio_capture, "count"), 1.0);
  JsonObject audio_browser;
  ASSERT_TRUE(child_object(audio, "browser_e2e", audio_browser));
  bool audio_browser_valid = false;
  ASSERT_TRUE(bool_field(audio_browser, "valid", audio_browser_valid));
  EXPECT_TRUE(audio_browser_valid);
  EXPECT_DOUBLE_EQ(number_field(audio_browser, "e2e_ms"), 185.0);

  JsonObject ai;
  ASSERT_TRUE(child_object(root, "ai", ai));
  bool ai_available = true;
  ASSERT_TRUE(bool_field(ai, "available", ai_available));
  EXPECT_FALSE(ai_available);
  JsonObject ai_stages;
  ASSERT_TRUE(child_object(ai, "stages_ms", ai_stages));
  JsonObject ai_seg;
  ASSERT_TRUE(child_object(ai_stages, "seg", ai_seg));
  EXPECT_GE(number_field(ai_seg, "count"), 0.0);
  JsonObject ai_total;
  ASSERT_TRUE(child_object(ai_stages, "total", ai_total));
  EXPECT_GE(number_field(ai_total, "count"), 0.0);

  JsonObject rtp;
  ASSERT_TRUE(child_object(root, "rtp", rtp));
  JsonObject video_rtp;
  ASSERT_TRUE(child_object(rtp, "video", video_rtp));
  EXPECT_GE(number_field(video_rtp, "packets_sent"), 1.0);
  JsonObject audio_rtp;
  ASSERT_TRUE(child_object(rtp, "audio", audio_rtp));
  EXPECT_GE(number_field(audio_rtp, "packets_sent"), 1.0);

  JsonObject rtcp;
  ASSERT_TRUE(child_object(root, "rtcp", rtcp));
  JsonObject video_rtcp;
  ASSERT_TRUE(child_object(rtcp, "video", video_rtcp));
  EXPECT_GE(number_field(video_rtcp, "sr_sent"), 1.0);
  JsonObject audio_rtcp;
  ASSERT_TRUE(child_object(rtcp, "audio", audio_rtcp));
  EXPECT_GE(number_field(audio_rtcp, "sr_sent"), 1.0);

  JsonObject browser_e2e;
  ASSERT_TRUE(child_object(root, "browser_e2e", browser_e2e));
  bool e2e_valid = false;
  ASSERT_TRUE(bool_field(browser_e2e, "valid", e2e_valid));
  EXPECT_TRUE(e2e_valid);
  EXPECT_EQ(number_field(browser_e2e, "report_count"), 8.0);
  EXPECT_DOUBLE_EQ(number_field(browser_e2e, "rtt_ms"), 30.0);
  EXPECT_DOUBLE_EQ(number_field(browser_e2e, "packet_loss"), 0.01);
  JsonObject browser_e2e_summary;
  ASSERT_TRUE(child_object(browser_e2e, "e2e_ms", browser_e2e_summary));
  EXPECT_EQ(number_field(browser_e2e_summary, "count"), 3.0);
  EXPECT_DOUBLE_EQ(number_field(browser_e2e_summary, "p50_ms"), 88.5);
  EXPECT_DOUBLE_EQ(number_field(browser_e2e_summary, "p95_ms"), 95.25);
  EXPECT_DOUBLE_EQ(number_field(browser_e2e_summary, "p99_ms"), 95.25);

  JsonObject clock;
  ASSERT_TRUE(child_object(root, "clock", clock));
  bool clock_valid = false;
  ASSERT_TRUE(bool_field(clock, "valid", clock_valid));
  EXPECT_TRUE(clock_valid);
  EXPECT_DOUBLE_EQ(number_field(clock, "offset_ms"), 123.4);
  EXPECT_DOUBLE_EQ(number_field(clock, "uncertainty_ms"), 0.8);
  EXPECT_EQ(number_field(clock, "samples"), 10.0);
}

TEST_F(AvLoopbackTest, PrimaryOperatorDrivesLadderAndManualConfigResetsFull)
{
  auto report = [](int count, bool bad) {
      std::string json = bad ?
        "{\"type\":\"e2e_report\",\"packetLoss\":0.08,\"rtt\":600,"
        "\"jitterBuffer\":10,\"videoBuffer\":20,\"totalPlayback\":35,"
        "\"decode\":5,\"fps\":8,\"framesDecoded\":10,"
        "\"framesDropped\":5,\"reportCount\":" :
        "{\"type\":\"e2e_report\",\"packetLoss\":0.0,\"rtt\":30,"
        "\"jitterBuffer\":10,\"videoBuffer\":20,\"totalPlayback\":35,"
        "\"decode\":5,\"fps\":30,\"framesDecoded\":20,"
        "\"framesDropped\":5,\"reportCount\":";
      return json + std::to_string(count) + "}";
    };
  auto viewer = create_browser("view-1", "viewer");
  ASSERT_TRUE(connect(viewer));
  auto operator_a = create_browser("op-a", "operator");
  ASSERT_TRUE(connect(operator_a));
  ASSERT_TRUE(wait_frames(operator_a, 1));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        const auto status = bridge_->status();
        return status.quality_controller_enabled &&
        status.quality_level == 0;
      }));
  EXPECT_EQ(bridge_->status().primary_session_id, "op-a");

  // A viewer's bad report does not drive the controller; the primary's good
  // report keeps the level at full.
  send_control(viewer, report(1, true));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_received >= 1;
      }));
  EXPECT_EQ(bridge_->status().e2e_reports_primary, 0u);
  send_control(operator_a, report(1, false));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 1;
      }));
  advance_time_ms(2'500, 100);
  EXPECT_EQ(bridge_->status().quality_level, 0);

  // A second operator does not replace the primary and does not drive it.
  auto operator_b = create_browser("op-b", "operator");
  ASSERT_TRUE(connect(operator_b));
  EXPECT_EQ(bridge_->status().primary_session_id, "op-a");
  send_control(operator_b, report(1, true));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_received >= 2;
      }));
  EXPECT_EQ(bridge_->status().e2e_reports_primary, 1u);
  send_control(operator_a, report(2, false));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 2;
      }));
  advance_time_ms(2'500, 100);
  EXPECT_EQ(bridge_->status().quality_level, 0);

  // The primary operator's bad report downgrades one level after a window.
  send_control(operator_a, report(3, true));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 3;
      }));
  advance_time_ms(2'500, 100);
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().quality_level >= 1;
      })) << bridge_->status().quality_level;

  // A newly added viewer does not change the primary.
  auto viewer2 = create_browser("view-2", "viewer");
  ASSERT_TRUE(connect(viewer2));
  EXPECT_EQ(bridge_->status().primary_session_id, "op-a");

  // Manual media_config resets the ladder to the full baseline and becomes
  // the new baseline (omitted geometry comes from the baseline, not L1).
  const size_t before = message_count(operator_a);
  send_control(
    operator_a,
    "{\"type\":\"media_config\",\"fps\":24,\"bitrate\":2500000}");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        for (size_t i = before; i < message_count(operator_a); ++i) {
          const std::string & message = message_at(operator_a, i);
          if (message.find("media_config_ack") != std::string::npos &&
          message.find("\"ok\":true") != std::string::npos)
          {
            return true;
          }
        }
        return false;
      }));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        const auto status = bridge_->status();
        const auto config = stage_->status().config;
        return status.quality_level == 0 &&
        status.media_configs_accepted >= 1 &&
        config.width == 64 && config.height == 48 &&
        config.fps == 24 && config.bitrate_bps == 2'500'000;
      }));

  // Cooldown observation: a bad report right after the manual reset does
  // not downgrade until the cooldown has passed.
  send_control(operator_a, report(4, true));
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().e2e_reports_primary >= 4;
      }));
  advance_time_ms(2'500, 100);
  EXPECT_EQ(bridge_->status().quality_level, 0);

  // Closing the primary hands over to the next operator; with no feedback
  // from it the ladder converges to L2 and never goes deeper.
  bridge_->close_session("op-a", "test");
  bridge_->poll();
  ASSERT_TRUE(
    wait_for(
      [&]() {
        return bridge_->status().primary_session_id == "op-b";
      }));
  advance_time_ms(30'000, 100);
  EXPECT_EQ(bridge_->status().quality_level, 2);
  advance_time_ms(10'000, 100);
  EXPECT_EQ(bridge_->status().quality_level, 2);
}

TEST_F(AvLoopbackTest, PerceptionChannelReceivesLatestOnlyBinary)
{
  auto browser = create_browser("perception-1", "viewer");
  ASSERT_TRUE(connect(browser));
  auto count_messages = [&browser]() {
      std::lock_guard<std::mutex> lock(browser->mutex);
      return browser->perception_messages.size();
    };
  auto last_message = [&browser]() {
      std::lock_guard<std::mutex> lock(browser->mutex);
      return browser->perception_messages.back();
    };
  const std::vector<uint8_t> first = {1, 2, 3, 4};
  EXPECT_TRUE(bridge_->submit_perception(first));
  ASSERT_TRUE(wait_for([&]() {return count_messages() == 1u;}));
  EXPECT_EQ(last_message(), first);
  const auto status = bridge_->status();
  EXPECT_EQ(status.session.perception_channels_open, 1u);
  EXPECT_GE(status.session.perception_messages_sent, 1u);
  EXPECT_GE(status.session.perception_bytes_sent, first.size());

  // Latest-only: two payloads submitted before the next pump; the older one
  // is replaced and counted instead of being sent.
  const std::vector<uint8_t> older = {9, 9};
  const std::vector<uint8_t> newer = {7, 7, 7};
  EXPECT_TRUE(bridge_->submit_perception(older));
  EXPECT_TRUE(bridge_->submit_perception(newer));
  ASSERT_TRUE(wait_for([&]() {return count_messages() == 2u;}));
  EXPECT_EQ(last_message(), newer);
  EXPECT_GE(bridge_->status().session.perception_messages_replaced, 1u);
}
}  // namespace
