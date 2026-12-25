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
#include "robot_webrtc/av/webrtc/av_webrtc_bridge.hpp"

#include <algorithm>
#include <utility>

#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
namespace
{
AvWebRtcSessionConfig session_config(const AvWebRtcBridgeConfig & config)
{
  AvWebRtcSessionConfig out;
  out.max_viewers = config.max_viewers;
  out.max_queue_bytes = config.max_queue_bytes;
  out.max_track_buffer_bytes = config.max_track_buffer_bytes;
  return out;
}
}  // namespace

AvWebRtcBridge::AvWebRtcBridge(
  AvWebRtcBridgeConfig config, EncodeStage * encode_stage)
: config_(std::move(config)),
  encode_stage_(encode_stage),
  ring_(config_.frame_meta_window_ns)
{
  config_.max_viewers = std::max<size_t>(config_.max_viewers, 1);
  config_.max_queue_bytes = std::max<size_t>(config_.max_queue_bytes, 1);
  config_.max_track_buffer_bytes = std::max<size_t>(config_.max_track_buffer_bytes, 1);
  AvWebRtcSink sink;
  sink.add_output =
    [this](const std::string & name, size_t max_bytes) -> AvWebRtcViewerOutput {
      AvWebRtcViewerOutput output;
      if (encode_stage_ == nullptr || !encode_stage_->running()) {
        return output;
      }
      const EncodeOutput added = encode_stage_->addOutput(name, max_bytes);
      output.id = added.id;
      output.queue = added.queue;
      return output;
    };
  sink.remove_output = [this](uint64_t output_id) {
      if (encode_stage_ != nullptr && output_id != 0) {
        encode_stage_->removeOutput(output_id);
      }
    };
  sink.request_keyframe = [this]() {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        keyframe_requests_++;
      }
      if (encode_stage_ != nullptr && encode_stage_->running()) {
        encode_stage_->requestKeyframe();
      }
    };
  session_ = std::make_unique<AvWebRtcSession>(
    session_config(config_), std::move(sink));
  session_->set_control_handler(
    [this](const std::string & session_id, const std::string & role,
    const AvControlCommand & command) {
      return handle_control(session_id, role, command);
    });
}

AvWebRtcBridge::~AvWebRtcBridge()
{
  stop();
}

void AvWebRtcBridge::start()
{
  bool register_output = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    register_output = !meta_output_registered_ && encode_stage_ != nullptr &&
      encode_stage_->running();
  }
  if (register_output) {
    const EncodeOutput output =
      encode_stage_->addOutput("meta", config_.max_queue_bytes);
    std::lock_guard<std::mutex> lock(mutex_);
    meta_output_id_ = output.id;
    meta_queue_ = output.queue;
    meta_output_registered_ = output.queue != nullptr;
  }
  update_media_state();
}

void AvWebRtcBridge::stop()
{
  uint64_t meta_output_id = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    meta_output_id = meta_output_id_;
    meta_output_id_ = 0;
    meta_queue_.reset();
    meta_output_registered_ = false;
  }
  if (encode_stage_ != nullptr && meta_output_id != 0) {
    encode_stage_->removeOutput(meta_output_id);
  }
  if (session_) {
    session_->close_all();
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ptt_session_id_.clear();
  }
  if (audio_port_ != nullptr) {
    audio_port_->release_ptt();
  }
}

void AvWebRtcBridge::set_pose_lookup(PoseLookup lookup)
{
  pose_lookup_ = std::move(lookup);
}

void AvWebRtcBridge::set_audio_port(AudioControlPort * port)
{
  audio_port_ = port;
}

void AvWebRtcBridge::set_ice_servers(
  const std::vector<common::IceServerEntry> & servers)
{
  session_->set_ice_servers(servers);
}

AvOfferOutcome AvWebRtcBridge::handle_offer(
  const std::string & session_id, const std::string & sdp,
  const std::string & role, bool ice_restart)
{
  return session_->apply_offer(session_id, sdp, role, ice_restart);
}

void AvWebRtcBridge::apply_candidate(
  const std::string & session_id, const std::string & candidate,
  const std::string & mid)
{
  session_->apply_candidate(session_id, candidate, mid);
}

void AvWebRtcBridge::close_session(
  const std::string & session_id, const std::string & reason)
{
  session_->close_session(session_id, reason);
  bool release_ptt = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ptt_session_id_.empty() && ptt_session_id_ == session_id) {
      ptt_session_id_.clear();
      release_ptt = true;
    }
  }
  if (release_ptt && audio_port_ != nullptr) {
    audio_port_->release_ptt();
  }
}

void AvWebRtcBridge::close_all()
{
  session_->close_all();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ptt_session_id_.clear();
  }
  if (audio_port_ != nullptr) {
    audio_port_->release_ptt();
  }
}

bool AvWebRtcBridge::poll_relay(std::string & type, common::SignalingRelay & out)
{
  return session_->poll_relay(type, out);
}

namespace
{
// media_state carries audio counters; refresh them at 1 Hz while discrete
// state changes are broadcast immediately.
constexpr int64_t kMediaStatePeriodNs = 1'000'000'000LL;
}  // namespace

AvMediaState AvWebRtcBridge::current_media_state() const
{
  AvMediaState state;
  state.encoder = "unavailable";
  state.max_viewers = config_.max_viewers;
  state.viewers = session_->open_sessions();
  if (audio_port_ != nullptr) {
    state.audio = audio_port_->audio_media_state();
  }
  if (encode_stage_ == nullptr) {
    return state;
  }
  const EncodeStageStatus status = encode_stage_->status();
  state.encoder = status.encoder_name.empty() ?
    (status.available ? "encoder" : "unavailable") : status.encoder_name;
  state.encoding = status.running && status.available;
  state.width = static_cast<int>(status.width != 0 ? status.width : status.config.width);
  state.height = static_cast<int>(status.height != 0 ? status.height : status.config.height);
  state.fps = status.config.fps;
  state.bitrate_bps = status.config.bitrate_bps;
  state.gop_frames = status.config.resolved_gop_frames();
  return state;
}

void AvWebRtcBridge::update_media_state(int64_t now_ns)
{
  AvMediaState state = current_media_state();
  if (encode_stage_ != nullptr) {
    const EncodeStageStatus status = encode_stage_->status();
    std::lock_guard<std::mutex> lock(mutex_);
    last_encode_error_ = status.error;
  }
  if (now_ns <= 0) {
    now_ns = common::monotonic_now_ns();
  }
  bool send = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bool discrete_changed = !has_last_media_state_;
    if (!discrete_changed) {
      const AvMediaState & prev = last_media_state_;
      discrete_changed = state.encoder != prev.encoder ||
        state.width != prev.width || state.height != prev.height ||
        state.fps != prev.fps || state.bitrate_bps != prev.bitrate_bps ||
        state.gop_frames != prev.gop_frames ||
        state.viewers != prev.viewers ||
        state.max_viewers != prev.max_viewers ||
        state.encoding != prev.encoding ||
        audio_media_state_changed(state.audio, prev.audio);
    }
    const bool periodic = !has_last_media_state_ ||
      now_ns - last_media_state_ns_ >= kMediaStatePeriodNs;
    if (discrete_changed || periodic) {
      last_media_state_ = state;
      last_media_state_ns_ = now_ns;
      has_last_media_state_ = true;
      send = true;
    }
  }
  if (send) {
    session_->set_media_state(state);
  }
}

void AvWebRtcBridge::poll(int64_t now_ns)
{
  if (encode_stage_ != nullptr) {
    std::shared_ptr<EncodedFrameQueue> queue;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      queue = meta_queue_;
    }
    if (queue) {
      for (int index = 0; index < 64; ++index) {
        const VideoAccessUnitPtr unit = queue->pop();
        if (!unit) {
          break;
        }
        PoseStamped map_from_base;
        PoseStamped base_from_camera;
        if (pose_lookup_) {
          pose_lookup_(unit->meta, map_from_base, base_from_camera);
        }
        const FrameMetaRecord record = make_frame_meta_record(
          *unit, map_from_base, base_from_camera);
        ring_.push(record);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          frame_meta_records_++;
          frame_meta_broadcasts_++;
        }
        session_->broadcast_frame_meta(record);
      }
    }
  }
  update_media_state(now_ns);
  process_pending_media_configs();
  session_->pump();
  std::vector<std::string> closed;
  std::vector<std::string> reasons;
  session_->take_closed_sessions(closed, &reasons);
  if (!closed.empty()) {
    bool release_ptt = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      viewers_closed_ += closed.size();
      last_closed_session_ = closed.back();
      last_closed_reason_ = reasons.empty() ? std::string() : reasons.back();
      for (const std::string & session_id : closed) {
        if (!ptt_session_id_.empty() && session_id == ptt_session_id_) {
          release_ptt = true;
          ptt_session_id_.clear();
        }
      }
    }
    if (release_ptt && audio_port_ != nullptr) {
      audio_port_->release_ptt();
    }
  }
}

void AvWebRtcBridge::process_pending_media_configs()
{
  if (encode_stage_ == nullptr) {
    return;
  }
  std::vector<PendingMediaConfig> pending;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending.swap(pending_media_configs_);
  }
  if (pending.empty()) {
    return;
  }
  const EncodeStageStatus status = encode_stage_->status();
  const AvMediaState state = current_media_state();
  std::vector<PendingMediaConfig> keep;
  for (PendingMediaConfig & item : pending) {
    const bool applied = status.config.fps == item.requested.fps &&
      status.config.bitrate_bps == item.requested.bitrate_bps &&
      (item.requested.width == 0 ||
      (status.config.width == item.requested.width &&
      status.config.height == item.requested.height));
    if (applied) {
      session_->send_control(
        item.session_id, media_config_ack_json(true, state, std::string()));
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_accepted_++;
      continue;
    }
    if (!status.error.empty() && status.error != item.initial_error) {
      session_->send_control(
        item.session_id, media_config_ack_json(false, state, status.error));
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_failed_++;
      continue;
    }
    keep.push_back(std::move(item));
  }
  if (!keep.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_media_configs_.insert(
      pending_media_configs_.begin(),
      std::make_move_iterator(keep.begin()), std::make_move_iterator(keep.end()));
  }
}

std::string AvWebRtcBridge::handle_control(
  const std::string & session_id, const std::string & role,
  const AvControlCommand & command)
{
  (void)session_id;
  if (command.type == AvControlCommandType::kE2eReport) {
    std::lock_guard<std::mutex> lock(mutex_);
    e2e_reports_received_++;
    return std::string();
  }
  if (command.type == AvControlCommandType::kAudioControl) {
    AudioMediaState state_before;
    if (audio_port_ != nullptr) {
      state_before = audio_port_->audio_media_state();
    }
    if (role != "operator" && role != "admin") {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        audio_controls_rejected_++;
      }
      return audio_control_ack_json(false, state_before, "forbidden");
    }
    if (audio_port_ == nullptr) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        audio_controls_rejected_++;
      }
      return audio_control_ack_json(false, state_before, "audio_unavailable");
    }
    std::string audio_error;
    if (!audio_port_->apply_audio_control(command.audio_control, audio_error)) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        audio_controls_rejected_++;
      }
      return audio_control_ack_json(
        false, audio_port_->audio_media_state(),
        audio_error.empty() ? std::string("audio_unavailable") : audio_error);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      audio_controls_accepted_++;
      if (command.audio_control.has_ptt_active) {
        if (command.audio_control.ptt_active) {
          ptt_session_id_ = session_id;
        } else if (ptt_session_id_ == session_id) {
          ptt_session_id_.clear();
        }
      }
    }
    return audio_control_ack_json(
      true, audio_port_->audio_media_state(), std::string());
  }
  if (command.type != AvControlCommandType::kMediaConfig) {
    return control_error_json("unsupported_type", command.raw_type);
  }
  AvMediaState state = current_media_state();
  if (role != "operator" && role != "admin") {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, "forbidden");
  }
  if (encode_stage_ == nullptr || !encode_stage_->running()) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, "encode_unavailable");
  }
  const EncodeStageStatus status = encode_stage_->status();
  AvMediaConfig current;
  current.width = state.width;
  current.height = state.height;
  current.fps = state.fps;
  current.bitrate_bps = state.bitrate_bps;
  AvMediaConfig resolved;
  std::string error;
  if (!resolve_media_config(command.media_config, current, resolved, error)) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, error);
  }
  // Resolution scaling lives in the media graph; until it is wired (ticket 12)
  // only fps/bitrate can change without changing the encoder input geometry.
  if (resolved.width != current.width || resolved.height != current.height) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, "resolution_change_unsupported");
  }
  VideoEncoderConfig config = status.config;
  config.width = resolved.width;
  config.height = resolved.height;
  config.fps = resolved.fps;
  config.bitrate_bps = resolved.bitrate_bps;
  std::vector<PendingMediaConfig> superseded;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    superseded.swap(pending_media_configs_);
  }
  for (const PendingMediaConfig & old : superseded) {
    session_->send_control(
      old.session_id, media_config_ack_json(false, state, "superseded"));
  }
  PendingMediaConfig pending;
  pending.session_id = session_id;
  pending.requested = resolved;
  pending.initial_error = status.error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_media_configs_.push_back(std::move(pending));
  }
  encode_stage_->requestReconfigure(config);
  return std::string();
}

size_t AvWebRtcBridge::viewer_count() const
{
  return session_->open_sessions();
}

AvWebRtcBridgeStatus AvWebRtcBridge::status() const
{
  AvWebRtcBridgeStatus out;
  out.session = session_->status();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    out.frame_meta_records = frame_meta_records_;
    out.frame_meta_broadcasts = frame_meta_broadcasts_;
    out.e2e_reports_received = e2e_reports_received_;
    out.audio_controls_accepted = audio_controls_accepted_;
    out.audio_controls_rejected = audio_controls_rejected_;
    out.media_configs_accepted = media_configs_accepted_;
    out.media_configs_rejected = media_configs_rejected_;
    out.media_configs_failed = media_configs_failed_;
    out.keyframe_requests = keyframe_requests_;
    out.viewers_closed = viewers_closed_;
    out.last_closed_session = last_closed_session_;
    out.last_closed_reason = last_closed_reason_;
    out.meta_output_registered = meta_output_registered_;
    out.last_encode_error = last_encode_error_;
  }
  out.frame_meta_buffer_size = ring_.size();
  out.encode_running = encode_stage_ != nullptr && encode_stage_->running();
  return out;
}
}  // namespace robot_webrtc::av
