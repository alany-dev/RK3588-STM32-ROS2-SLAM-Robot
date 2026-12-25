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
#include "robot_webrtc/av/audio/echo_canceller.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_WEBRTC_APM
#include "webrtc/common.h"
#include "webrtc/modules/audio_processing/include/audio_processing.h"

namespace robot_webrtc::av
{
namespace
{
class WebRtcEchoCanceller : public EchoCanceller
{
public:
  WebRtcEchoCanceller(
    webrtc::AudioProcessing * apm, int sample_rate, int delay_ms)
  : apm_(apm), sample_rate_(sample_rate), delay_ms_(delay_ms),
    near_(static_cast<size_t>(std::max(1, sample_rate / 50)), 0.0F),
    far_(static_cast<size_t>(std::max(1, sample_rate / 50)), 0.0F),
    out_(static_cast<size_t>(std::max(1, sample_rate / 50)), 0.0F) {}

  ~WebRtcEchoCanceller() override
  {
    delete apm_;
  }

  const char * name() const override {return "webrtc_apm";}

  bool process(
    const int16_t * near, const int16_t * far, int frames,
    int16_t * out) override
  {
    if (apm_ == nullptr || near == nullptr || far == nullptr || out == nullptr ||
      frames <= 0 || static_cast<size_t>(frames) > near_.size())
    {
      return false;
    }
    for (int i = 0; i < frames; ++i) {
      near_[i] = static_cast<float>(near[i]) / 32768.0F;
      far_[i] = static_cast<float>(far[i]) / 32768.0F;
    }
    const float * far_plane[1] = {far_.data()};
    const float * near_plane[1] = {near_.data()};
    float * out_plane[1] = {out_.data()};
    // The far-end reference must be analyzed before the near-end frame; the
    // board delay is supplied every frame (0.3.1 returns BAD_DATA otherwise).
    int rc = apm_->AnalyzeReverseStream(
      far_plane, frames, sample_rate_, webrtc::AudioProcessing::kMono);
    if (rc != 0) {
      return false;
    }
    apm_->set_stream_delay_ms(delay_ms_);
    rc = apm_->ProcessStream(
      near_plane, frames, sample_rate_, webrtc::AudioProcessing::kMono,
      sample_rate_, webrtc::AudioProcessing::kMono, out_plane);
    if (rc != 0) {
      return false;
    }
    for (int i = 0; i < frames; ++i) {
      const float value = std::clamp(out_[i], -1.0F, 1.0F);
      out[i] = static_cast<int16_t>(std::lround(value * 32767.0F));
    }
    return true;
  }

private:
  webrtc::AudioProcessing * apm_ = nullptr;
  int sample_rate_ = 0;
  int delay_ms_ = 0;
  // Sized for the largest APM frame the pipeline can send (20 ms).
  std::vector<float> near_;
  std::vector<float> far_;
  std::vector<float> out_;
};
}  // namespace

std::unique_ptr<EchoCanceller> create_webrtc_echo_canceller(
  const AudioConfig & config, std::string & error)
{
  error.clear();
  if (config.sample_rate != 48000) {
    error = "aec_requires_48khz";
    return nullptr;
  }
  webrtc::Config apm_config;
  apm_config.Set<webrtc::DelayAgnostic>(new webrtc::DelayAgnostic(true));
  apm_config.Set<webrtc::ExtendedFilter>(new webrtc::ExtendedFilter(true));
  webrtc::AudioProcessing * apm = webrtc::AudioProcessing::Create(apm_config);
  if (apm == nullptr) {
    error = "apm_create_failed";
    return nullptr;
  }
  // Modules must be enabled before Initialize(): in 0.3.1 enabling after
  // Initialize leaves the AEC a no-op.
  apm->echo_cancellation()->Enable(true);
  apm->echo_cancellation()->set_suppression_level(
    webrtc::EchoCancellation::kModerateSuppression);
  apm->noise_suppression()->Enable(true);
  apm->noise_suppression()->set_level(webrtc::NoiseSuppression::kModerate);
  apm->gain_control()->Enable(true);
  apm->gain_control()->set_mode(webrtc::GainControl::kAdaptiveDigital);
  apm->gain_control()->set_target_level_dbfs(3);
  apm->high_pass_filter()->Enable(true);
  const int init = apm->Initialize(
    48000, 48000, 48000, webrtc::AudioProcessing::kMono,
    webrtc::AudioProcessing::kMono, webrtc::AudioProcessing::kMono);
  if (init != 0) {
    error = "apm_initialize_failed: " + std::to_string(init);
    delete apm;
    return nullptr;
  }
  return std::make_unique<WebRtcEchoCanceller>(
    apm, config.sample_rate, config.aec_delay_ms);
}
}  // namespace robot_webrtc::av

#else

namespace robot_webrtc::av
{
std::unique_ptr<EchoCanceller> create_webrtc_echo_canceller(
  const AudioConfig &, std::string & error)
{
  error = "built without webrtc_audio_processing";
  return nullptr;
}
}  // namespace robot_webrtc::av

#endif
