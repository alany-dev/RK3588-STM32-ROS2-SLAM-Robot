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
#include "robot_webrtc/av/audio/audio_codec.hpp"

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_OPUS
#include <opus/opus.h>

namespace robot_webrtc::av
{
namespace
{
class OpusAudioCodec : public AudioCodec
{
public:
  OpusAudioCodec(
    const AudioConfig & config, OpusEncoder * encoder, OpusDecoder * decoder)
  : config_(config), encoder_(encoder), decoder_(decoder) {}

  ~OpusAudioCodec() override
  {
    if (encoder_) {
      opus_encoder_destroy(encoder_);
    }
    if (decoder_) {
      opus_decoder_destroy(decoder_);
    }
  }

  const char * name() const override {return "opus";}

  int encode(
    const int16_t * pcm, int frame_samples,
    std::vector<uint8_t> & packet) override
  {
    if (!encoder_ || pcm == nullptr || frame_samples <= 0) {
      return -1;
    }
    packet.resize(config_.max_packet_bytes);
    const opus_int32 bytes = opus_encode(
      encoder_, pcm, frame_samples, packet.data(),
      static_cast<opus_int32>(packet.size()));
    if (bytes < 0) {
      packet.clear();
      return -1;
    }
    packet.resize(static_cast<size_t>(bytes));
    return static_cast<int>(bytes);
  }

  int decode(
    const uint8_t * data, size_t size, int16_t * pcm, int max_samples,
    bool fec = false) override
  {
    if (!decoder_ || pcm == nullptr || max_samples <= 0) {
      return -1;
    }
    if (data == nullptr || size == 0) {
      return opus_decode(decoder_, nullptr, 0, pcm, max_samples, 0);
    }
    if (size >
      static_cast<size_t>(std::numeric_limits<opus_int32>::max()))
    {
      return -1;
    }
    return opus_decode(
      decoder_, data, static_cast<opus_int32>(size), pcm, max_samples,
      fec ? 1 : 0);
  }

private:
  AudioConfig config_;
  OpusEncoder * encoder_ = nullptr;
  OpusDecoder * decoder_ = nullptr;
};
}  // namespace

std::unique_ptr<AudioCodec> create_opus_audio_codec(
  const AudioConfig & config, std::string & error)
{
  error.clear();
  int opus_error = OPUS_OK;
  OpusEncoder * encoder = opus_encoder_create(
    config.sample_rate, 1, OPUS_APPLICATION_VOIP, &opus_error);
  if (!encoder || opus_error != OPUS_OK) {
    error = std::string("opus_encoder_create: ") + opus_strerror(opus_error);
    if (encoder) {
      opus_encoder_destroy(encoder);
    }
    return nullptr;
  }
  OpusDecoder * decoder = opus_decoder_create(
    config.sample_rate, 1, &opus_error);
  if (!decoder || opus_error != OPUS_OK) {
    error = std::string("opus_decoder_create: ") + opus_strerror(opus_error);
    if (decoder) {
      opus_decoder_destroy(decoder);
    }
    opus_encoder_destroy(encoder);
    return nullptr;
  }
  // 20 ms / 32 kbps / mono / complexity 5 / FEC on / DTX off (ticket 03).
  const int ctl_ok =
    opus_encoder_ctl(encoder, OPUS_SET_BITRATE(config.opus_bitrate_bps)) == OPUS_OK &&
    opus_encoder_ctl(encoder, OPUS_SET_COMPLEXITY(config.opus_complexity)) == OPUS_OK &&
    opus_encoder_ctl(encoder, OPUS_SET_INBAND_FEC(config.opus_fec ? 1 : 0)) == OPUS_OK &&
    opus_encoder_ctl(encoder, OPUS_SET_DTX(config.opus_dtx ? 1 : 0)) == OPUS_OK &&
    opus_encoder_ctl(encoder, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE)) == OPUS_OK &&
    opus_encoder_ctl(
    encoder, OPUS_SET_PACKET_LOSS_PERC(config.opus_packet_loss_percent)) == OPUS_OK;
  if (!ctl_ok) {
    error = "opus_encoder_ctl failed";
    opus_decoder_destroy(decoder);
    opus_encoder_destroy(encoder);
    return nullptr;
  }
  return std::make_unique<OpusAudioCodec>(config, encoder, decoder);
}
}  // namespace robot_webrtc::av

#else

namespace robot_webrtc::av
{
std::unique_ptr<AudioCodec> create_opus_audio_codec(
  const AudioConfig &, std::string & error)
{
  error = "built without Opus";
  return nullptr;
}
}  // namespace robot_webrtc::av

#endif
