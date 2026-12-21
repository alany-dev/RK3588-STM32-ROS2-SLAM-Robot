// Pure audio policy for the RK3588 robot: speaker volume mapping and the
// half-duplex fallback when board AEC is unavailable. No ALSA/WebRTC deps so
// the same logic is unit-tested on the dev host (audio_policy_test.cpp).
#pragma once

#include <cmath>
#include <cstdint>

namespace robot_audio {

// ES8388 'PCM' (numid 31) is a 0..192 raw control, 0.5 dB per step, 0 dB at
// raw_max, mute at raw 0. A UI volume of P percent means P/100 linear
// amplitude gain, i.e. 20*log10(P/100) dB, so the raw value is
// raw_max + (20*log10(P/100)) / db_step. 40% -> raw 176 (-8 dB). Mapping
// percent linearly onto the raw range (40% -> 77, -57.5 dB) is inaudible on
// this codec and is not used.
inline int volume_percent_to_raw(int percent, int raw_min, int raw_max,
                                 double db_step) {
  if (percent <= 0) return raw_min;
  if (percent >= 100) return raw_max;
  if (db_step <= 0.0 || raw_max <= raw_min) return raw_max;
  const double db = 20.0 * std::log10(static_cast<double>(percent) / 100.0);
  double raw = static_cast<double>(raw_max) + db / db_step;
  if (raw < raw_min) raw = raw_min;
  if (raw > raw_max) raw = raw_max;
  return static_cast<int>(std::lround(raw));
}

// AEC failure fallback: robot microphone is muted while the speaker path is
// active (any decoded browser audio is being played), and restored when the
// speaker is idle. PTT still opens/closes the browser-to-robot direction
// independently; this gate only protects the robot-to-browser direction.
struct AudioDegradeState {
  bool aec_available = true;
  bool playback_active = false;

  bool degraded() const { return !aec_available; }
  bool mic_muted() const { return !aec_available && playback_active; }
};

}  // namespace robot_audio