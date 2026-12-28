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
  out.audio_enabled = config.audio_enabled;
  out.now_fn = config.now_fn;
  out.realtime_fn = config.realtime_fn;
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
  config_.media_stats_period_ns = std::max<int64_t>(
    config_.media_stats_period_ns, 100'000'000LL);
  if (!config_.now_fn) {
    config_.now_fn = common::monotonic_now_ns;
  }
  if (!config_.realtime_fn) {
    config_.realtime_fn = common::realtime_now_ns;
  }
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
  session_->set_media_stats(&media_stats_);
  session_->set_audio_source(
    AvWebRtcAudioSource{
      [this](EncodedAudioPacket & packet) {
        return audio_packet_port_ != nullptr &&
        audio_packet_port_->take_encoded_packet(packet);
      },
      [this](
        const std::string & session_id, const std::string & role,
        const uint8_t * data, size_t size) {
        handle_remote_audio(session_id, role, data, size);
      }});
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

void AvWebRtcBridge::set_audio_packet_port(AudioPacketPort * port)
{
  audio_packet_port_ = port;
}

void AvWebRtcBridge::set_active_controller(const std::string & session_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_controller_id_ = session_id;
  primary_refresh_pending_ = true;
}

void AvWebRtcBridge::set_ai_branch_metrics(const AiBranchMetrics & metrics)
{
  media_stats_.set_ai_branch_metrics(metrics);
}

bool AvWebRtcBridge::submit_perception(std::vector<uint8_t> payload)
{
  if (!session_) {
    return false;
  }
  return session_->submit_perception(std::move(payload));
}

int64_t AvWebRtcBridge::now_ns_or_default(int64_t now_ns) const
{
  if (now_ns > 0) {
    return now_ns;
  }
  return config_.now_fn ? config_.now_fn() : common::monotonic_now_ns();
}

MediaStatsSnapshot AvWebRtcBridge::media_stats(int64_t now_ns) const
{
  return media_stats_.snapshot(now_ns_or_default(now_ns));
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
  const AvOfferOutcome outcome =
    session_->apply_offer(session_id, sdp, role, ice_restart);
  if (outcome == AvOfferOutcome::kAccepted) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      viewer_e2e_.erase(session_id);
    }
    refresh_primary(now_ns_or_default(0));
  }
  return outcome;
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
    viewer_e2e_.erase(session_id);
    if (!ptt_session_id_.empty() && ptt_session_id_ == session_id) {
      ptt_session_id_.clear();
      release_ptt = true;
    }
  }
  if (release_ptt && audio_port_ != nullptr) {
    audio_port_->release_ptt();
  }
  refresh_primary(now_ns_or_default(0));
}

void AvWebRtcBridge::close_all()
{
  session_->close_all();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ptt_session_id_.clear();
    viewer_e2e_.clear();
  }
  if (audio_port_ != nullptr) {
    audio_port_->release_ptt();
  }
  if (quality_controller_) {
    quality_controller_->reset_feedback(now_ns_or_default(0) / 1'000'000LL);
  }
  refresh_primary(now_ns_or_default(0));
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
  if (quality_controller_) {
    state.quality_level = quality_controller_->current_level();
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
        state.quality_level != prev.quality_level ||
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
  now_ns = now_ns_or_default(now_ns);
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
  ensure_quality_controller();
  bool refresh_primary_pending = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    refresh_primary_pending = primary_refresh_pending_;
    primary_refresh_pending_ = false;
  }
  if (refresh_primary_pending) {
    refresh_primary(now_ns);
  }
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
        viewer_e2e_.erase(session_id);
        if (!ptt_session_id_.empty() && session_id == ptt_session_id_) {
          release_ptt = true;
          ptt_session_id_.clear();
        }
      }
    }
    if (release_ptt && audio_port_ != nullptr) {
      audio_port_->release_ptt();
    }
    refresh_primary(now_ns);
  }
  process_pending_media_configs();
  if (quality_controller_) {
    quality_controller_->tick(now_ns / 1'000'000LL);
  }
  update_media_state(now_ns);
  broadcast_quality_if_changed();
  broadcast_media_stats_if_due(now_ns);
}

void AvWebRtcBridge::refresh_primary(int64_t now_ns)
{
  std::string active_controller;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_controller = active_controller_id_;
  }
  const AvWebRtcSessionStatus session_status = session_->status();
  std::string next_primary;
  if (!active_controller.empty()) {
    for (const AvViewerStatus & viewer : session_status.viewer_list) {
      if (viewer.role == "operator" &&
        viewer.session_id == active_controller)
      {
        next_primary = viewer.session_id;
        break;
      }
    }
  } else {
    uint64_t best_order = 0;
    bool have_best = false;
    for (const AvViewerStatus & viewer : session_status.viewer_list) {
      if (viewer.role != "operator") {
        continue;
      }
      if (!have_best || viewer.join_order < best_order) {
        have_best = true;
        best_order = viewer.join_order;
        next_primary = viewer.session_id;
      }
    }
  }
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (next_primary != primary_session_id_) {
      primary_session_id_ = next_primary;
      primary_changes_++;
      changed = true;
    }
  }
  if (changed && quality_controller_) {
    quality_controller_->reset_feedback(now_ns / 1'000'000LL);
  }
}

void AvWebRtcBridge::ensure_quality_controller()
{
  if (quality_controller_initialized_) {
    return;
  }
  if (encode_stage_ == nullptr || !encode_stage_->running()) {
    return;
  }
  const EncodeStageStatus status = encode_stage_->status();
  const int width = status.width != 0 ?
    static_cast<int>(status.width) : status.config.width;
  const int height = status.height != 0 ?
    static_cast<int>(status.height) : status.config.height;
  if (width <= 0 || height <= 0) {
    return;
  }
  AdaptiveVideoParams baseline;
  baseline.width = width;
  baseline.height = height;
  baseline.fps = status.config.fps;
  baseline.bitrate_bps = status.config.bitrate_bps;
  const VideoEncoderConfig base_config = status.config;
  auto controller = std::make_unique<AdaptiveQualityController>(
    config_.adaptive_quality, baseline,
    [this, base_config](
      int, const AdaptiveVideoParams & params) {
      if (encode_stage_ == nullptr) {
        return;
      }
      VideoEncoderConfig config = base_config;
      config.width = params.width;
      config.height = params.height;
      config.fps = params.fps;
      config.bitrate_bps = params.bitrate_bps;
      encode_stage_->requestReconfigure(config);
    });
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quality_controller_ = std::move(controller);
    quality_controller_initialized_ = true;
    has_last_quality_level_ = true;
    last_quality_level_ = 0;
  }
  media_stats_.set_quality(0, baseline);
}

void AvWebRtcBridge::handle_remote_audio(
  const std::string & session_id, const std::string & role,
  const uint8_t * data, size_t size)
{
  if (role != "operator" && role != "admin") {
    return;
  }
  if (audio_port_ == nullptr || audio_packet_port_ == nullptr) {
    return;
  }
  const AudioMediaState state = audio_port_->audio_media_state();
  bool allowed = true;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state.ptt_mode) {
      allowed = !ptt_session_id_.empty() && ptt_session_id_ == session_id;
    }
  }
  if (!allowed || data == nullptr || size == 0) {
    return;
  }
  audio_packet_port_->push_remote_packet(data, size);
}

void AvWebRtcBridge::broadcast_quality_if_changed()
{
  if (!quality_controller_) {
    return;
  }
  const int level = quality_controller_->current_level();
  const AdaptiveVideoParams params = quality_controller_->current_params();
  media_stats_.set_quality(level, params);
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_last_quality_level_) {
      has_last_quality_level_ = true;
      last_quality_level_ = level;
    } else if (level != last_quality_level_) {
      last_quality_level_ = level;
      quality_events_++;
      changed = true;
    }
  }
  if (!changed) {
    return;
  }
  std::string reason;
  const auto events = quality_controller_->events();
  if (!events.empty()) {
    reason = events.back().kind;
  }
  session_->broadcast_control(quality_level_json(level, params, reason));
}

void AvWebRtcBridge::broadcast_media_stats_if_due(int64_t now_ns)
{
  if (session_->open_sessions() == 0) {
    return;
  }
  if (last_media_stats_ns_ != 0 &&
    now_ns - last_media_stats_ns_ < config_.media_stats_period_ns)
  {
    return;
  }
  last_media_stats_ns_ = now_ns;
  if (audio_port_ != nullptr) {
    media_stats_.set_audio_media_state(audio_port_->audio_media_state());
  }
  const MediaStatsSnapshot snapshot = media_stats_.snapshot(now_ns);
  media_stats_sequence_++;
  const std::string payload = media_stats_json(snapshot, media_stats_sequence_);
  size_t targets = 0;
  const AvWebRtcSessionStatus session_status = session_->status();
  for (const AvViewerStatus & viewer : session_status.viewer_list) {
    if (viewer.control_open) {
      targets++;
    }
  }
  session_->broadcast_control(payload);
  if (targets > 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    media_stats_messages_sent_ += targets;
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
  if (command.type == AvControlCommandType::kE2eReport) {
    const int64_t now_ns = now_ns_or_default(0);
    const AvE2eReport & report = command.e2e;
    bool is_primary = false;
    bool feed = false;
    AdaptiveE2eReport adaptive_report;
    BrowserE2eMetrics browser_metrics;
    BrowserAudioE2eMetrics audio_metrics;
    uint64_t report_count = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      e2e_reports_received_++;
      ViewerE2eState & state = viewer_e2e_[session_id];
      if (report.report_count > 0 && state.has_last_report_count &&
        report.report_count <= state.last_report_count)
      {
        return std::string();
      }
      if (report.report_count > 0) {
        state.has_last_report_count = true;
        state.last_report_count = report.report_count;
      }
      uint64_t drop_delta = 0;
      if (state.has_last_dropped &&
        report.frames_dropped >= state.last_frames_dropped)
      {
        drop_delta = report.frames_dropped - state.last_frames_dropped;
      }
      state.last_frames_dropped = report.frames_dropped;
      state.has_last_dropped = true;
      state.reports++;
      report_count = report.report_count > 0 ?
        report.report_count : state.reports;
      is_primary = !primary_session_id_.empty() &&
        session_id == primary_session_id_;
      if (is_primary) {
        e2e_reports_primary_++;
        feed = quality_controller_ != nullptr;
        adaptive_report.loss_percent = report.packet_loss * 100.0;
        adaptive_report.rtt_ms = report.rtt_ms;
        adaptive_report.jitter_buffer_ms = report.jitter_buffer_ms;
        adaptive_report.video_buffer_ms = report.video_buffer_ms;
        adaptive_report.total_playback_ms = report.total_playback_ms;
        adaptive_report.decode_ms = report.decode_ms;
        adaptive_report.fps = report.fps;
        adaptive_report.frames_decoded = report.frames_decoded;
        adaptive_report.frames_dropped = report.frames_dropped;
        adaptive_report.frame_drop_delta = drop_delta;
        adaptive_report.report_count = report_count;
        browser_metrics.valid = true;
        browser_metrics.session_id = session_id;
        browser_metrics.report_count = report_count;
        browser_metrics.jitter_buffer_ms = report.jitter_buffer_ms;
        browser_metrics.decode_ms = report.decode_ms;
        browser_metrics.video_buffer_ms = report.video_buffer_ms;
        browser_metrics.total_playback_ms = report.total_playback_ms;
        browser_metrics.rtt_ms = report.rtt_ms;
        browser_metrics.packet_loss = report.packet_loss;
        browser_metrics.fps = report.fps;
        browser_metrics.frames_decoded = report.frames_decoded;
        browser_metrics.frames_dropped = report.frames_dropped;
        browser_metrics.frame_drop_delta = drop_delta;
        if (report.audio.valid) {
          audio_metrics.valid = true;
          audio_metrics.e2e_ms = report.audio.e2e_ms;
          audio_metrics.jitter_buffer_ms = report.audio.jitter_buffer_ms;
          audio_metrics.decode_ms = report.audio.decode_ms;
          audio_metrics.playout_ms = report.audio.playout_ms;
          audio_metrics.fps = report.audio.fps;
          audio_metrics.packets_received = report.audio.packets_received;
          audio_metrics.packets_lost = report.audio.packets_lost;
        }
      }
    }
    if (is_primary) {
      media_stats_.set_browser_e2e(browser_metrics, audio_metrics, now_ns);
      if (!report.e2e_samples_ms.empty()) {
        for (const double sample_ms : report.e2e_samples_ms) {
          media_stats_.observe_browser_e2e(sample_ms, now_ns);
        }
      } else if (report.has_e2e_ms) {
        media_stats_.observe_browser_e2e(report.e2e_ms, now_ns);
      }
      if (report.has_clock_offset) {
        media_stats_.set_clock_offset(
          report.clock_offset_ms,
          report.has_clock_uncertainty ?
          report.clock_offset_uncertainty_ms : 0.0,
          report.clock_offset_samples, now_ns);
      }
      if (feed && quality_controller_) {
        quality_controller_->on_report(
          adaptive_report, now_ns / 1'000'000LL);
      }
    }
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
  ensure_quality_controller();
  const EncodeStageStatus status = encode_stage_->status();
  AvMediaConfig current;
  if (quality_controller_) {
    const AdaptiveVideoParams baseline = quality_controller_->baseline();
    current.width = baseline.width;
    current.height = baseline.height;
    current.fps = baseline.fps;
    current.bitrate_bps = baseline.bitrate_bps;
  } else {
    current.width = state.width;
    current.height = state.height;
    current.fps = state.fps;
    current.bitrate_bps = state.bitrate_bps;
  }
  AvMediaConfig resolved;
  std::string error;
  if (!resolve_media_config(command.media_config, current, resolved, error)) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, error);
  }
  const int active_width = status.width != 0 ?
    static_cast<int>(status.width) : status.config.width;
  const int active_height = status.height != 0 ?
    static_cast<int>(status.height) : status.config.height;
  if ((resolved.width != active_width || resolved.height != active_height) &&
    !status.scaler_available)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      media_configs_rejected_++;
    }
    return media_config_ack_json(false, state, "resolution_change_unsupported");
  }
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
  if (quality_controller_) {
    AdaptiveVideoParams baseline;
    baseline.width = resolved.width;
    baseline.height = resolved.height;
    baseline.fps = resolved.fps;
    baseline.bitrate_bps = resolved.bitrate_bps;
    quality_controller_->on_manual_config(
      baseline, now_ns_or_default(0) / 1'000'000LL);
  } else {
    VideoEncoderConfig config = status.config;
    config.width = resolved.width;
    config.height = resolved.height;
    config.fps = resolved.fps;
    config.bitrate_bps = resolved.bitrate_bps;
    encode_stage_->requestReconfigure(config);
  }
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
    out.e2e_reports_primary = e2e_reports_primary_;
    out.media_stats_messages_sent = media_stats_messages_sent_;
    out.primary_changes = primary_changes_;
    out.quality_level = quality_controller_ ?
      quality_controller_->current_level() : -1;
    out.quality_events = quality_events_;
    out.primary_session_id = primary_session_id_;
    out.active_controller_id = active_controller_id_;
    out.quality_controller_enabled = quality_controller_initialized_;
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
  out.audio_packets_sent = out.session.audio_packets_sent;
  out.audio_bytes_sent = out.session.audio_bytes_sent;
  out.audio_packets_received = out.session.audio_packets_received;
  out.audio_bytes_received = out.session.audio_bytes_received;
  if (encode_stage_ != nullptr) {
    const EncodeStageStatus encode_status = encode_stage_->status();
    out.scaler_available = encode_status.scaler_available;
    out.scaler_name = encode_status.scaler_name;
  }
  return out;
}
}  // namespace robot_webrtc::av
