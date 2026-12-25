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
#include "robot_webrtc/av/webrtc/av_webrtc_diagnostics.hpp"

#include <utility>

namespace robot_webrtc::av
{
namespace
{
void add(
  std::vector<AvWebRtcDiagnosticField> & fields, const std::string & key,
  const std::string & value)
{
  fields.push_back(AvWebRtcDiagnosticField{key, value});
}
}  // namespace

std::vector<AvWebRtcDiagnosticField> av_webrtc_diagnostics_fields(
  const AvWebRtcRuntimeStatus & status)
{
  std::vector<AvWebRtcDiagnosticField> fields;
  const AvWebRtcSessionStatus & session = status.bridge.session;
  add(fields, "webrtc.enabled", status.streaming ? "true" : "false");
  add(
    fields, "webrtc.signaling_configured",
    status.signaling_configured ? "true" : "false");
  add(fields, "webrtc.signaling_state", status.signaling_state);
  if (!status.signaling_error.empty()) {
    add(fields, "webrtc.signaling_error", status.signaling_error);
  }
  add(fields, "webrtc.max_viewers", std::to_string(session.max_viewers));
  add(fields, "webrtc.viewers", std::to_string(session.viewers));
  add(fields, "webrtc.offers_received", std::to_string(session.offers_received));
  add(fields, "webrtc.offers_accepted", std::to_string(session.offers_accepted));
  add(
    fields, "webrtc.offers_rejected_busy",
    std::to_string(session.offers_rejected_busy));
  add(
    fields, "webrtc.offers_rejected_invalid",
    std::to_string(session.offers_rejected_invalid));
  add(
    fields, "webrtc.ice_restart_requests",
    std::to_string(session.ice_restart_requests));
  add(
    fields, "webrtc.ice_restart_fallbacks",
    std::to_string(session.ice_restart_fallbacks));
  add(fields, "webrtc.reconnects", std::to_string(session.reconnects));
  add(fields, "webrtc.pli_requests", std::to_string(session.pli_requests));
  add(
    fields, "webrtc.keyframe_requests",
    std::to_string(session.keyframe_requests));
  add(fields, "webrtc.frames_sent", std::to_string(session.frames_sent));
  add(fields, "webrtc.keyframes_sent", std::to_string(session.keyframes_sent));
  add(fields, "webrtc.bytes_sent", std::to_string(session.bytes_sent));
  add(
    fields, "webrtc.frames_dropped_waiting_keyframe",
    std::to_string(session.frames_dropped_waiting_keyframe));
  add(
    fields, "webrtc.frames_dropped_track_buffer",
    std::to_string(session.frames_dropped_track_buffer));
  add(fields, "webrtc.send_failures", std::to_string(session.send_failures));
  add(
    fields, "webrtc.control_messages_received",
    std::to_string(session.control_messages_received));
  add(
    fields, "webrtc.control_messages_sent",
    std::to_string(session.control_messages_sent));
  add(
    fields, "webrtc.frame_meta_messages_sent",
    std::to_string(session.frame_meta_messages_sent));
  add(
    fields, "webrtc.connections_established",
    std::to_string(session.connections_established));
  add(
    fields, "webrtc.frame_meta_records",
    std::to_string(status.bridge.frame_meta_records));
  add(
    fields, "webrtc.frame_meta_broadcasts",
    std::to_string(status.bridge.frame_meta_broadcasts));
  add(
    fields, "webrtc.frame_meta_buffer_records",
    std::to_string(status.bridge.frame_meta_buffer_size));
  add(
    fields, "webrtc.e2e_reports_received",
    std::to_string(status.bridge.e2e_reports_received));
  add(
    fields, "webrtc.e2e_reports_primary",
    std::to_string(status.bridge.e2e_reports_primary));
  add(
    fields, "webrtc.primary_changes",
    std::to_string(status.bridge.primary_changes));
  add(
    fields, "webrtc.primary_session_id", status.bridge.primary_session_id);
  add(
    fields, "webrtc.active_controller_id",
    status.bridge.active_controller_id);
  add(
    fields, "webrtc.quality_controller_enabled",
    status.bridge.quality_controller_enabled ? "true" : "false");
  add(
    fields, "webrtc.quality_level",
    std::to_string(status.bridge.quality_level));
  add(
    fields, "webrtc.quality_events",
    std::to_string(status.bridge.quality_events));
  add(
    fields, "webrtc.media_stats_messages_sent",
    std::to_string(status.bridge.media_stats_messages_sent));
  add(
    fields, "webrtc.scaler_available",
    status.bridge.scaler_available ? "true" : "false");
  add(fields, "webrtc.scaler_name", status.bridge.scaler_name);
  add(
    fields, "webrtc.audio_tracks_open",
    std::to_string(session.audio_tracks_open));
  add(
    fields, "webrtc.audio_packets_sent",
    std::to_string(status.bridge.audio_packets_sent));
  add(
    fields, "webrtc.audio_bytes_sent",
    std::to_string(status.bridge.audio_bytes_sent));
  add(
    fields, "webrtc.audio_packets_received",
    std::to_string(status.bridge.audio_packets_received));
  add(
    fields, "webrtc.audio_bytes_received",
    std::to_string(status.bridge.audio_bytes_received));
  add(fields, "webrtc.ping_requests", std::to_string(session.ping_requests));
  add(fields, "webrtc.pongs_sent", std::to_string(session.pongs_sent));
  add(
    fields, "webrtc.pong_failures", std::to_string(session.pong_failures));
  add(
    fields, "webrtc.audio_controls_accepted",
    std::to_string(status.bridge.audio_controls_accepted));
  add(
    fields, "webrtc.audio_controls_rejected",
    std::to_string(status.bridge.audio_controls_rejected));
  add(
    fields, "webrtc.media_configs_accepted",
    std::to_string(status.bridge.media_configs_accepted));
  add(
    fields, "webrtc.media_configs_rejected",
    std::to_string(status.bridge.media_configs_rejected));
  add(
    fields, "webrtc.media_configs_failed",
    std::to_string(status.bridge.media_configs_failed));
  add(
    fields, "webrtc.bridge_keyframe_requests",
    std::to_string(status.bridge.keyframe_requests));
  add(
    fields, "webrtc.viewers_closed",
    std::to_string(status.bridge.viewers_closed));
  if (!status.bridge.last_closed_session.empty()) {
    add(
      fields, "webrtc.last_closed_session",
      status.bridge.last_closed_session);
    add(fields, "webrtc.last_closed_reason", status.bridge.last_closed_reason);
  }
  add(
    fields, "webrtc.meta_output_registered",
    status.bridge.meta_output_registered ? "true" : "false");
  add(
    fields, "webrtc.encode_running",
    status.bridge.encode_running ? "true" : "false");
  if (!status.bridge.last_encode_error.empty()) {
    add(fields, "webrtc.encode_error", status.bridge.last_encode_error);
  }
  for (const AvViewerStatus & viewer : session.viewer_list) {
    const std::string prefix = "webrtc.viewer." + viewer.session_id + ".";
    add(fields, prefix + "role", viewer.role);
    add(fields, prefix + "join_order", std::to_string(viewer.join_order));
    add(fields, prefix + "track_open", viewer.track_open ? "true" : "false");
    add(
      fields, prefix + "control_open",
      viewer.control_open ? "true" : "false");
    add(
      fields, prefix + "audio_track_open",
      viewer.audio_track_open ? "true" : "false");
    add(
      fields, prefix + "audio_packets_sent",
      std::to_string(viewer.audio_packets_sent));
    add(
      fields, prefix + "audio_bytes_sent",
      std::to_string(viewer.audio_bytes_sent));
    add(
      fields, prefix + "audio_packets_received",
      std::to_string(viewer.audio_packets_received));
    add(
      fields, prefix + "audio_bytes_received",
      std::to_string(viewer.audio_bytes_received));
    add(fields, prefix + "frames_sent", std::to_string(viewer.frames_sent));
    add(
      fields, prefix + "keyframes_sent",
      std::to_string(viewer.keyframes_sent));
    add(fields, prefix + "bytes_sent", std::to_string(viewer.bytes_sent));
    add(fields, prefix + "pli_count", std::to_string(viewer.pli_count));
    add(fields, prefix + "reconnects", std::to_string(viewer.reconnects));
  }
  return fields;
}
}  // namespace robot_webrtc::av
