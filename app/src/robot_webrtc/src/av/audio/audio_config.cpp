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
#include "robot_webrtc/av/audio/audio_config.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace robot_webrtc::av
{
namespace
{
const AudioConfig kDefaults;

template<typename T>
std::string range_warning(
  const char * name, const T & value, const T & minimum, const T & maximum,
  const T & fallback)
{
  std::ostringstream out;
  out << name << "=" << value << " outside [" << minimum << ", " << maximum <<
    "]; using " << fallback;
  return out.str();
}

void warn_empty(
  std::vector<std::string> & warnings, const char * name, std::string & value,
  const std::string & fallback)
{
  if (value.empty()) {
    warnings.push_back(std::string(name) + " must not be empty; using " + fallback);
    value = fallback;
  }
}
}  // namespace

AudioConfigValidation validate_audio_config(const AudioConfig & raw)
{
  AudioConfigValidation result;
  result.config = raw;
  AudioConfig & config = result.config;
  std::vector<std::string> & warnings = result.warnings;
  auto check_int = [&warnings](
    const char * name, int & value, int minimum, int maximum, int fallback) {
      if (value < minimum || value > maximum) {
        warnings.push_back(
          range_warning(name, value, minimum, maximum, fallback));
        value = fallback;
      }
    };
  auto check_size = [&warnings](
    const char * name, size_t & value, size_t minimum, size_t maximum,
    size_t fallback) {
      if (value < minimum || value > maximum) {
        warnings.push_back(
          range_warning(name, value, minimum, maximum, fallback));
        value = fallback;
      }
    };

  if (config.sample_rate != 48000) {
    warnings.push_back(
      range_warning("sample_rate", config.sample_rate, 48000, 48000, 48000));
    config.sample_rate = 48000;
  }
  if (config.channels != 2) {
    warnings.push_back(range_warning("channels", config.channels, 2, 2, 2));
    config.channels = 2;
  }
  if (config.period_frames < 480 || config.period_frames > 2880 ||
    (config.period_frames % 480) != 0)
  {
    warnings.push_back(
      range_warning(
        "period_frames", config.period_frames, 480, 2880, kDefaults.period_frames));
    config.period_frames = kDefaults.period_frames;
  }
  check_int("periods", config.periods, 2, 16, kDefaults.periods);
  if (config.prefill_periods < 1 || config.prefill_periods > config.periods) {
    const int fallback = std::min(kDefaults.prefill_periods, config.periods);
    warnings.push_back(
      range_warning(
        "prefill_periods", config.prefill_periods, 1, config.periods, fallback));
    config.prefill_periods = fallback;
  }
  check_int(
    "half_duplex_hangover_periods", config.half_duplex_hangover_periods,
    0, 50, kDefaults.half_duplex_hangover_periods);
  warn_empty(warnings, "device", config.device, kDefaults.device);
  warn_empty(
    warnings, "fallback_device", config.fallback_device,
    kDefaults.fallback_device);
  warn_empty(
    warnings, "mixer_device", config.mixer_device, kDefaults.mixer_device);
  warn_empty(
    warnings, "volume_control", config.volume_control,
    kDefaults.volume_control);
  warn_empty(
    warnings, "capture_mute_control", config.capture_mute_control,
    kDefaults.capture_mute_control);
  warn_empty(
    warnings, "capture_mute_fallback_control",
    config.capture_mute_fallback_control,
    kDefaults.capture_mute_fallback_control);
  warn_empty(
    warnings, "capture_gain_left_control", config.capture_gain_left_control,
    kDefaults.capture_gain_left_control);
  warn_empty(
    warnings, "capture_gain_right_control", config.capture_gain_right_control,
    kDefaults.capture_gain_right_control);
  if (config.volume_raw_min < 0 ||
    config.volume_raw_min >= config.volume_raw_max)
  {
    warnings.push_back(
      "volume_raw range must satisfy 0 <= min < max; using " +
      std::to_string(kDefaults.volume_raw_min) + ".." +
      std::to_string(kDefaults.volume_raw_max));
    config.volume_raw_min = kDefaults.volume_raw_min;
    config.volume_raw_max = kDefaults.volume_raw_max;
  }
  if (!std::isfinite(config.volume_db_step) || config.volume_db_step <= 0.0 ||
    config.volume_db_step > 10.0)
  {
    warnings.push_back(
      range_warning(
        "volume_db_step", config.volume_db_step, 0.0, 10.0,
        kDefaults.volume_db_step));
    config.volume_db_step = kDefaults.volume_db_step;
  }
  check_int(
    "volume_percent", config.volume_percent, 0, 100,
    kDefaults.volume_percent);
  check_int(
    "capture_gain_raw", config.capture_gain_raw, 0, 8,
    kDefaults.capture_gain_raw);
  check_int(
    "aec_delay_ms", config.aec_delay_ms, 0, 2000,
    kDefaults.aec_delay_ms);
  check_int(
    "aec_failure_threshold", config.aec_failure_threshold, 1, 100,
    kDefaults.aec_failure_threshold);
  check_int(
    "opus_bitrate_bps", config.opus_bitrate_bps, 6000, 510000,
    kDefaults.opus_bitrate_bps);
  check_int(
    "opus_complexity", config.opus_complexity, 0, 10,
    kDefaults.opus_complexity);
  check_int(
    "opus_packet_loss_percent", config.opus_packet_loss_percent, 0, 100,
    kDefaults.opus_packet_loss_percent);
  check_size(
    "remote_queue_packets", config.remote_queue_packets, 1, 100,
    kDefaults.remote_queue_packets);
  check_size(
    "encoded_queue_packets", config.encoded_queue_packets, 1, 1000,
    kDefaults.encoded_queue_packets);
  check_size(
    "max_packet_bytes", config.max_packet_bytes, 100, 65536,
    kDefaults.max_packet_bytes);
  check_int(
    "max_consecutive_failures", config.max_consecutive_failures, 1, 100,
    kDefaults.max_consecutive_failures);
  check_int(
    "reopen_backoff_ms", config.reopen_backoff_ms, 0, 60000,
    kDefaults.reopen_backoff_ms);
  warn_empty(warnings, "state_topic", config.state_topic, kDefaults.state_topic);
  return result;
}

int audio_period_ms(const AudioConfig & config)
{
  if (config.sample_rate <= 0) {
    return 0;
  }
  return (config.period_frames * 1000 + config.sample_rate / 2) /
         config.sample_rate;
}

int audio_buffer_ms(const AudioConfig & config)
{
  if (config.sample_rate <= 0) {
    return 0;
  }
  const int64_t frames =
    static_cast<int64_t>(config.period_frames) * config.periods;
  return static_cast<int>(
    (frames * 1000 + config.sample_rate / 2) / config.sample_rate);
}
}  // namespace robot_webrtc::av
