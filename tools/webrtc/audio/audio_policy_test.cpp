// Host-runnable tests for audio_policy.hpp (g++ -std=c++17 audio_policy_test.cpp).
#include "audio_policy.hpp"
#include <cstdio>
using namespace robot_audio;
static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)
int main() {
  // ES8388 PCM: raw 0..192, 0.5 dB/step, 0 dB at 192.
  CHECK(volume_percent_to_raw(0, 0, 192, 0.5) == 0);
  CHECK(volume_percent_to_raw(100, 0, 192, 0.5) == 192);
  CHECK(volume_percent_to_raw(40, 0, 192, 0.5) == 176);
  CHECK(volume_percent_to_raw(50, 0, 192, 0.5) == 180);
  CHECK(volume_percent_to_raw(10, 0, 192, 0.5) == 152);
  CHECK(volume_percent_to_raw(-5, 0, 192, 0.5) == 0);
  CHECK(volume_percent_to_raw(150, 0, 192, 0.5) == 192);
  CHECK(volume_percent_to_raw(40, 0, 192, 0.0) == 0);  // invalid step fails safe to mute
  // 'Output 1' 0..33, 1.5 dB/step, +4.5 dB at raw 33.
  CHECK(volume_percent_to_raw(100, 0, 33, 1.5) == 33);
  CHECK(volume_percent_to_raw(40, 0, 33, 1.5) == 28);
  // Half-duplex gate: only mutes when AEC is unavailable AND playback runs.
  { AudioDegradeState s; CHECK(!s.degraded()); CHECK(!s.mic_muted());
    s.playback_active = true; CHECK(!s.mic_muted()); }
  { AudioDegradeState s; s.aec_available = false; s.playback_active = false;
    CHECK(s.degraded()); CHECK(!s.mic_muted());
    s.playback_active = true; CHECK(s.mic_muted());
    s.playback_active = false; CHECK(!s.mic_muted()); }
  if (failures == 0) std::printf("audio_policy_test: PASS\n");
  return failures == 0 ? 0 : 1;
}