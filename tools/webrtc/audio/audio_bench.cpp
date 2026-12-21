// Board-side audio benchmark for the RK3588 robot (ES8388 / rockchipes8388).
// Subcommands:
//   hw        query hw:0,0 + plughw:0,0 capabilities and open/configure results
//   duplex    stereo 48k full-duplex run with prefill+start and xrun accounting
//   xrun      inject capture/playback stalls and verify snd_pcm_recover + re-prefill
//   plughw    mono/stereo 48k open + duplex on plughw:0,0 (usage: plughw <channels>)
//   mixer     dump amixer simple controls + /dev/snd permissions (parsed from /proc/asound)
//   opus      Opus 20 ms frame encode/decode sizes + round-trip SNR
//   aec [mode]  real loopback with WebRTC APM (AEC/NS/AGC), ERLE; mode full|ptt|off
//   latency   white-noise loopback cross-correlation, ms resolution (usage: latency <period> <blocks>)
// Output: one JSON document on stdout. Timing: monotonic ms since process start.
#include <alsa/asoundlib.h>
#include <opus/opus.h>
#include "webrtc/common.h"
#include "webrtc/modules/audio_processing/include/audio_processing.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <sys/stat.h>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#include "audio_json.hpp"
using robot_audio::J;

namespace {
constexpr int kRate = 48000;
constexpr int kCh = 2;
double nowMs() { timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6; }
double dbRatio(double a, double b) { return 20.0 * std::log10((a + 1e-12) / (b + 1e-12)); }

struct HwCfg { unsigned period = 960, periods = 4; unsigned target_rate = 48000; unsigned out_period = 0, out_buffer = 0; int channels = 2; std::string dev = "hw:0,0"; };
int configure(snd_pcm_t* p, const HwCfg& c) {
  snd_pcm_hw_params_t* h; snd_pcm_hw_params_alloca(&h);
  snd_pcm_hw_params_any(p, h);
  int r = snd_pcm_hw_params_set_access(p, h, SND_PCM_ACCESS_RW_INTERLEAVED); if (r) return r;
  r = snd_pcm_hw_params_set_format(p, h, SND_PCM_FORMAT_S16_LE); if (r) return r;
  r = snd_pcm_hw_params_set_channels(p, h, (unsigned)c.channels); if (r) return r;
  r = snd_pcm_hw_params_set_rate(p, h, (unsigned)c.target_rate, 0); if (r) return r;
  int dir = 0;
  snd_pcm_uframes_t per = c.period;
  r = snd_pcm_hw_params_set_period_size_near(p, h, &per, &dir); if (r) return r;
  snd_pcm_uframes_t buf = per * c.periods;
  r = snd_pcm_hw_params_set_buffer_size_near(p, h, &buf); if (r) return r;
  r = snd_pcm_hw_params(p, h); if (r) return r;
  return 0;
}
int open_pcm(snd_pcm_t** c, snd_pcm_t** p, const HwCfg& cfg, std::string* err) {
  int rc = snd_pcm_open(c, cfg.dev.c_str(), SND_PCM_STREAM_CAPTURE, 0);
  if (rc < 0) { if (err) *err = snd_strerror(rc); return rc; }
  rc = snd_pcm_open(p, cfg.dev.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
  if (rc < 0) { snd_pcm_close(*c); *c = nullptr; if (err) *err = snd_strerror(rc); return rc; }
  rc = configure(*c, cfg); if (rc == 0) rc = configure(*p, cfg);
  if (rc < 0) { snd_pcm_close(*c); snd_pcm_close(*p); *c = *p = nullptr; if (err) *err = snd_strerror(rc); return rc; }
  return 0;
}
int prefill(snd_pcm_t* p, unsigned per, int ch, int periods) {
  std::vector<short> sil((size_t)per * ch, 0);
  for (int i = 0; i < periods; ++i) { int w = snd_pcm_writei(p, sil.data(), per); if (w < 0) return w; }
  return 0;
}

struct DuplexResult {
  int periods_run = 0, blocks_cap = 0, blocks_play = 0, write_xruns = 0, read_xruns = 0;
  int recover_ok = 0, recover_fail = 0, read_errors = 0, write_errors = 0;
  unsigned period = 0, buffer = 0; int channels = 0;
  double elapsed_ms = 0, max_block_ms = 0, sum_block_ms = 0;
  double cap_rms_l = 0, cap_rms_r = 0, cap_peak = 0;
  int final_cap_state = 0, final_play_state = 0;
  std::vector<double> block_ms;
};
void recover_stream(snd_pcm_t* pcm, int err, DuplexResult& res, bool is_capture) {
  int rc = snd_pcm_recover(pcm, err, 1);
  if (rc == 0) res.recover_ok++; else res.recover_fail++;
  (void)is_capture;
}
// Runs a duplex session on already-open, configured pcm handles. If stall_capture_s
// or stall_play_s > 0 the loop injects that stall once at block 40 (used by xrun).
DuplexResult run_duplex(snd_pcm_t* c, snd_pcm_t* p, const HwCfg& cfg, int n_periods,
                        double stall_capture_s, double stall_play_s, int tone_block, bool keep_trace) {
  DuplexResult r; r.channels = cfg.channels;
  snd_pcm_hw_params_t* h1; snd_pcm_hw_params_alloca(&h1);
  if (snd_pcm_hw_params_current(c, h1) == 0) { int d; snd_pcm_uframes_t pp = 0, bb = 0; snd_pcm_hw_params_get_period_size(h1, &pp, &d); snd_pcm_hw_params_get_buffer_size(h1, &bb); r.period = (unsigned)pp; r.buffer = (unsigned)bb; }
  std::vector<short> buf((size_t)r.period * cfg.channels), cbuf((size_t)r.period * cfg.channels);
  for (size_t i = 0; i < buf.size(); ++i) buf[i] = (short)(std::sin(2 * M_PI * 1000.0 * (i / cfg.channels) / kRate) * 0.3 * 32767.0);
  std::vector<short> sil(buf.size(), 0);
  if (prefill(p, r.period, cfg.channels, 4) != 0) { r.write_errors++; return r; }
  snd_pcm_start(c);
  double t0 = nowMs(); double prev_t = t0;
  double sum_sq_l = 0, sum_sq_r = 0; int n_cap = 0; short peak = 0;
  for (int i = 0; i < n_periods; ++i) {
    const bool tone = tone_block >= 0 && i >= tone_block && i < tone_block + 6;
    const short* wsrc = tone ? buf.data() : sil.data();
    int w = snd_pcm_writei(p, wsrc, r.period);
    if (w < 0) {
      if (w == -EPIPE || w == -ESTRPIPE) { r.write_xruns++; recover_stream(p, w, r, false); prefill(p, r.period, cfg.channels, 4); snd_pcm_start(p); }
      else r.write_errors++;
    } else r.blocks_play++;
    int n = 0; while (n < (int)r.period) {
      int got = snd_pcm_readi(c, cbuf.data() + (size_t)n * cfg.channels, r.period - n);
      if (got < 0) {
        if (got == -EPIPE || got == -ESTRPIPE) { r.read_xruns++; recover_stream(c, got, r, true); snd_pcm_start(c); }
        else r.read_errors++;
        break;
      }
      n += got;
    }
    if (n >= (int)r.period) {
      r.blocks_cap++;
      for (unsigned j = 0; j < r.period; ++j) {
        double l = cbuf[(size_t)j * cfg.channels] / 32768.0;
        double rr = cfg.channels > 1 ? cbuf[(size_t)j * cfg.channels + 1] / 32768.0 : 0.0;
        sum_sq_l += l * l; sum_sq_r += rr * rr; n_cap++;
        short a = std::abs(cbuf[(size_t)j * cfg.channels]); if (a > peak) peak = a;
      }
    }
    double t = nowMs(); double d = t - prev_t; prev_t = t; if (keep_trace) r.block_ms.push_back(d);
    if (d > r.max_block_ms) r.max_block_ms = d;
    r.sum_block_ms += d;
    if (stall_capture_s > 0 && i == 40) { /* stop reading */ double s = nowMs(); while (nowMs() - s < stall_capture_s * 1000.0) { /* busy-ish */ struct timespec ts{0, 5000000}; nanosleep(&ts, nullptr); } }
    if (stall_play_s > 0 && i == 40) { /* stop writing */ double s = nowMs(); while (nowMs() - s < stall_play_s * 1000.0) { struct timespec ts{0, 5000000}; nanosleep(&ts, nullptr); } }
  }
  r.elapsed_ms = nowMs() - t0;
  r.cap_rms_l = std::sqrt(sum_sq_l / (n_cap ? n_cap : 1)); r.cap_rms_r = std::sqrt(sum_sq_r / (n_cap ? n_cap : 1));
  r.cap_peak = peak;
  snd_pcm_state_t s1 = snd_pcm_state(c), s2 = snd_pcm_state(p);
  r.final_cap_state = (int)s1; r.final_play_state = (int)s2;
  return r;
}

J cfg_json(const HwCfg& cfg, const DuplexResult& r) {
  J o = J::obj();
  o.set("device", J::str(cfg.dev)); o.set("channels", J::num(cfg.channels));
  o.set("period_frames", J::num(r.period)); o.set("buffer_frames", J::num(r.buffer));
  o.set("periods", J::num(r.period ? r.buffer / r.period : 0));
  o.set("period_ms", J::num(r.period / 48.0)); o.set("buffer_ms", J::num(r.buffer / 48.0));
  return o;
}
J duplex_json(const DuplexResult& r) {
  J o = J::obj();
  o.set("periods_run", J::num(r.periods_run)); o.set("blocks_capture", J::num(r.blocks_cap));
  o.set("blocks_played", J::num(r.blocks_play));
  o.set("write_xruns", J::num(r.write_xruns)); o.set("read_xruns", J::num(r.read_xruns));
  o.set("recover_ok", J::num(r.recover_ok)); o.set("recover_fail", J::num(r.recover_fail));
  o.set("read_errors", J::num(r.read_errors)); o.set("write_errors", J::num(r.write_errors));
  o.set("elapsed_ms", J::num(r.elapsed_ms)); o.set("max_block_ms", J::num(r.max_block_ms));
  o.set("avg_block_ms", J::num(r.periods_run ? r.sum_block_ms / r.periods_run : 0));
  o.set("capture_rms_left", J::num(r.cap_rms_l)); o.set("capture_rms_right", J::num(r.cap_rms_r));
  o.set("capture_peak", J::num(r.cap_peak));
  o.set("final_capture_state", J::num(r.final_cap_state)); o.set("final_play_state", J::num(r.final_play_state));
  J trace = J::arr(); for (double v : r.block_ms) trace.add(J::num(v)); o.set("block_ms_trace", std::move(trace));
  return o;
}

J cmd_hw() {
  J o = J::obj();
  const char* devs[] = {"hw:0,0", "plughw:0,0"};
  J arr = J::arr();
  for (const char* dev : devs) {
    J d = J::obj(); d.set("device", J::str(dev));
    snd_pcm_t* pcm = nullptr; int r = snd_pcm_open(&pcm, dev, SND_PCM_STREAM_PLAYBACK, 0);
    if (r < 0) { d.set("open_error", J::str(snd_strerror(r))); arr.add(std::move(d)); continue; }
    snd_pcm_hw_params_t* h; snd_pcm_hw_params_alloca(&h); snd_pcm_hw_params_any(pcm, h);
    snd_pcm_hw_params_set_access(pcm, h, SND_PCM_ACCESS_RW_INTERLEAVED);
    snd_pcm_hw_params_set_format(pcm, h, SND_PCM_FORMAT_S16_LE);
    unsigned chmin = 0, chmax = 0; snd_pcm_hw_params_get_channels_min(h, &chmin); snd_pcm_hw_params_get_channels_max(h, &chmax);
    d.set("channels_min", J::num(chmin)); d.set("channels_max", J::num(chmax));
    unsigned rmin = 0, rmax = 0; snd_pcm_hw_params_get_rate_min(h, &rmin, nullptr); snd_pcm_hw_params_get_rate_max(h, &rmax, nullptr);
    d.set("rate_min", J::num(rmin)); d.set("rate_max", J::num(rmax));
    snd_pcm_hw_params_set_channels(pcm, h, 2); snd_pcm_hw_params_set_rate(pcm, h, kRate, 0);
    int dir = 0; snd_pcm_uframes_t per = 960; snd_pcm_hw_params_set_period_size_near(pcm, h, &per, &dir);
    snd_pcm_uframes_t buf = 3840; r = snd_pcm_hw_params_set_buffer_size_near(pcm, h, &buf);
    J cfgs = J::arr();
    for (int ch : {1, 2}) {
      snd_pcm_hw_params_t* x; snd_pcm_hw_params_alloca(&x); snd_pcm_hw_params_any(pcm, x);
      snd_pcm_hw_params_set_access(pcm, x, SND_PCM_ACCESS_RW_INTERLEAVED);
      snd_pcm_hw_params_set_format(pcm, x, SND_PCM_FORMAT_S16_LE);
      int e1 = snd_pcm_hw_params_set_channels(pcm, x, (unsigned)ch);
      int e2 = snd_pcm_hw_params_set_rate(pcm, x, kRate, 0);
      snd_pcm_uframes_t psize = 960; int dd = 0; int e3 = snd_pcm_hw_params_set_period_size_near(pcm, x, &psize, &dd);
      snd_pcm_uframes_t bsize = psize * 4; int e4 = snd_pcm_hw_params_set_buffer_size_near(pcm, x, &bsize);
      int e = e1 ? e1 : (e2 ? e2 : (e3 ? e3 : (e4 ? e4 : snd_pcm_hw_params(pcm, x))));
      J cj = J::obj(); cj.set("channels", J::num(ch)); cj.set("ok", J::boolean(e == 0));
      if (e) cj.set("error", J::str(snd_strerror(e)));
      else { cj.set("period_frames", J::num(psize)); cj.set("buffer_frames", J::num(bsize)); }
      cfgs.add(std::move(cj));
    }
    d.set("config_48k_s16le", std::move(cfgs));
    d.set("default_period_frames", J::num(per)); d.set("default_buffer_frames", J::num(buf));
    snd_pcm_close(pcm); arr.add(std::move(d));
  }
  o.set("devices", std::move(arr));
  return o;
}

J cmd_duplex(double seconds, double stall_c, double stall_p, bool trace) {
  HwCfg cfg; cfg.dev = "hw:0,0"; cfg.channels = 2;
  snd_pcm_t *c = nullptr, *p = nullptr; std::string err;
  J o = J::obj();
  int rc = open_pcm(&c, &p, cfg, &err);
  if (rc < 0) { o.set("error", J::str("open/configure: " + err)); return o; }
  int nper = (int)std::lround(seconds * 1000.0 / 20.0);
  DuplexResult r = run_duplex(c, p, cfg, nper, stall_c, stall_p, -1, trace); r.periods_run = nper;
  o.set("config", cfg_json(cfg, r)); o.set("result", duplex_json(r));
  snd_pcm_drop(p); snd_pcm_drop(c); snd_pcm_close(p); snd_pcm_close(c);
  return o;
}

J cmd_xrun(double seconds, double stall_s, bool capture_side) {
  HwCfg cfg; cfg.dev = "hw:0,0"; cfg.channels = 2;
  snd_pcm_t *c = nullptr, *p = nullptr; std::string err;
  J o = J::obj();
  int rc = open_pcm(&c, &p, cfg, &err);
  if (rc < 0) { o.set("error", J::str("open/configure: " + err)); return o; }
  int nper = (int)std::lround(seconds * 1000.0 / 20.0);
  DuplexResult r = run_duplex(c, p, cfg, nper, capture_side ? stall_s : 0.0, capture_side ? 0.0 : stall_s, -1, false);
  r.periods_run = nper;
  o.set("injected", J::str(capture_side ? "capture stall" : "playback stall"));
  o.set("stall_s", J::num(stall_s));
  o.set("config", cfg_json(cfg, r)); o.set("result", duplex_json(r));
  snd_pcm_drop(p); snd_pcm_drop(c); snd_pcm_close(p); snd_pcm_close(c);
  return o;
}

J cmd_plughw(int channels, double seconds) {
  HwCfg cfg; cfg.dev = "plughw:0,0"; cfg.channels = channels;
  snd_pcm_t *c = nullptr, *p = nullptr; std::string err;
  J o = J::obj(); o.set("requested_channels", J::num(channels));
  int rc = open_pcm(&c, &p, cfg, &err);
  if (rc < 0) { o.set("error", J::str("open/configure: " + err)); return o; }
  int nper = (int)std::lround(seconds * 1000.0 / 20.0);
  DuplexResult r = run_duplex(c, p, cfg, nper, 0, 0, 20, false); r.periods_run = nper;
  o.set("config", cfg_json(cfg, r)); o.set("result", duplex_json(r));
  snd_pcm_drop(p); snd_pcm_drop(c); snd_pcm_close(p); snd_pcm_close(c);
  return o;
}

J cmd_mixer() {
  J o = J::obj(); J ctrls = J::arr();
  snd_mixer_t* m = nullptr; snd_mixer_open(&m, 0); snd_mixer_attach(m, "hw:0"); snd_mixer_selem_register(m, nullptr, nullptr); snd_mixer_load(m);
  for (snd_mixer_elem_t* e = snd_mixer_first_elem(m); e; e = snd_mixer_elem_next(e)) {
    if (snd_mixer_elem_get_type(e) != SND_MIXER_ELEM_SIMPLE) continue;
    snd_mixer_selem_id_t* id; snd_mixer_selem_id_alloca(&id); snd_mixer_selem_get_id(e, id);
    const char* name = snd_mixer_selem_id_get_name(id);
    J c = J::obj(); c.set("name", J::str(name)); c.set("index", J::num(snd_mixer_selem_id_get_index(id)));
    bool has_vol = snd_mixer_selem_has_playback_volume(e) || snd_mixer_selem_has_capture_volume(e);
    c.set("has_volume", J::boolean(has_vol));
    if (has_vol) {
      long mn = 0, mx = 0; if (snd_mixer_selem_has_playback_volume(e)) snd_mixer_selem_get_playback_volume_range(e, &mn, &mx);
      else snd_mixer_selem_get_capture_volume_range(e, &mn, &mx);
      c.set("raw_min", J::num(mn)); c.set("raw_max", J::num(mx));
      long cur = 0; if (snd_mixer_selem_has_playback_volume(e)) snd_mixer_selem_get_playback_volume(e, SND_MIXER_SCHN_FRONT_LEFT, &cur);
      else snd_mixer_selem_get_capture_volume(e, SND_MIXER_SCHN_FRONT_LEFT, &cur);
      c.set("raw_current_left", J::num(cur));
    }
    bool sw = snd_mixer_selem_has_playback_switch(e) || snd_mixer_selem_has_capture_switch(e); c.set("has_switch", J::boolean(sw));
    if (sw) { int v = 0; if (snd_mixer_selem_has_playback_switch(e)) snd_mixer_selem_get_playback_switch(e, SND_MIXER_SCHN_FRONT_LEFT, &v); else snd_mixer_selem_get_capture_switch(e, SND_MIXER_SCHN_FRONT_LEFT, &v); c.set("switch_current", J::boolean(v != 0)); }
    ctrls.add(std::move(c));
  }
  o.set("simple_controls", std::move(ctrls));
  // /dev/snd ownership + current process groups.
  J perms = J::arr();
  const char* nodes[] = {"/dev/snd/controlC0", "/dev/snd/pcmC0D0c", "/dev/snd/pcmC0D0p", "/dev/snd/timer"};
  for (const char* n : nodes) {
    struct stat st; if (stat(n, &st) != 0) continue;
    J p = J::obj(); p.set("node", J::str(n)); char mode[16]; std::snprintf(mode, sizeof(mode), "%04o", st.st_mode & 07777); p.set("mode", J::str(mode));
    p.set("uid", J::num(st.st_uid)); p.set("gid", J::num(st.st_gid)); perms.add(std::move(p));
  }
  o.set("device_nodes", std::move(perms));
  snd_mixer_close(m);
  return o;
}

J cmd_opus() {
  J o = J::obj();
  int err = 0; OpusEncoder* enc = opus_encoder_create(kRate, 1, OPUS_APPLICATION_VOIP, &err);
  if (err != OPUS_OK) { o.set("error", J::str("opus_encoder_create failed")); return o; }
  int bitrate = 32000; opus_encoder_ctl(enc, OPUS_SET_BITRATE(bitrate));
  opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(5)); opus_encoder_ctl(enc, OPUS_SET_INBAND_FEC(1));
  opus_encoder_ctl(enc, OPUS_SET_DTX(0)); opus_encoder_ctl(enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
  opus_encoder_ctl(enc, OPUS_SET_PACKET_LOSS_PERC(10));
  OpusDecoder* dec = opus_decoder_create(kRate, 1, &err);
  int actual = 0, fec = 0, dtx = 0, comp = 0;
  opus_encoder_ctl(enc, OPUS_GET_BITRATE(&actual)); opus_encoder_ctl(enc, OPUS_GET_INBAND_FEC(&fec));
  opus_encoder_ctl(enc, OPUS_GET_DTX(&dtx)); opus_encoder_ctl(enc, OPUS_GET_COMPLEXITY(&comp));
  o.set("applied", J::str("opus 20ms mono 48k, 32kbps, complexity 5, FEC on, DTX off"));
  o.set("bitrate_bps", J::num(actual)); o.set("complexity", J::num(comp));
  o.set("fec", J::boolean(fec != 0)); o.set("dtx", J::boolean(dtx != 0));
  std::vector<short> pcm(960 * 6); std::vector<unsigned char> pkt(4000); std::vector<int> sizes;
  std::vector<short> ref, dec_all;
  for (int f = 0; f < 100; ++f) {
    for (int i = 0; i < 960; ++i) {
      double t = (f * 960 + i) / (double)kRate;
      double v = 0.2 * std::sin(2 * M_PI * 300 * t) + 0.1 * std::sin(2 * M_PI * 1500 * t);
      pcm[i] = (short)(v * 32767);
    }
    int n = opus_encode(enc, pcm.data(), 960, pkt.data(), (opus_int32)pkt.size());
    if (n < 0) { o.set("encode_error", J::str(opus_strerror(n))); break; }
    sizes.push_back(n);
    ref.insert(ref.end(), pcm.begin(), pcm.begin() + 960);
    std::vector<short> decbuf(960); int d = opus_decode(dec, pkt.data(), n, decbuf.data(), 960, 0);
    if (d > 0) dec_all.insert(dec_all.end(), decbuf.begin(), decbuf.begin() + d);
  }
  J sj = J::arr(); double sum = 0, mn = 1e9, mx = 0;
  for (int s : sizes) { sj.add(J::num(s)); sum += s; mn = std::min(mn, (double)s); mx = std::max(mx, (double)s); }
  o.set("packet_bytes", std::move(sj));
  o.set("packet_bytes_avg", J::num(sizes.empty() ? 0 : sum / sizes.size()));
  o.set("packet_bytes_min", J::num(mn)); o.set("packet_bytes_max", J::num(mx));
  // Opus has algorithmic delay; compare with the best sample lag instead of frame-aligned samples.
  double best_snr = -1e9; int best_lag = 0;
  const int kmax = 2000;
  for (int lag = -kmax; lag <= kmax; ++lag) {
    int n = (int)std::min(ref.size(), dec_all.size()) - std::abs(lag);
    if (n <= 0) continue;
    double s = 0, e = 0;
    for (int i = 0; i < n; ++i) {
      double x = ref[i + std::max(0, lag)] / 32768.0, y = dec_all[i + std::max(0, -lag)] / 32768.0;
      s += x * x; e += (x - y) * (x - y);
    }
    double snr = 10.0 * std::log10((s + 1e-12) / (e + 1e-12));
    if (snr > best_snr) { best_snr = snr; best_lag = lag; }
  }
  o.set("roundtrip_snr_db", J::num(best_snr));
  o.set("roundtrip_best_lag_samples", J::num(best_lag));
  opus_encoder_destroy(enc);
  if (dec) opus_decoder_destroy(dec);
  return o;
}

// Real acoustic loopback through the codec capture path. Frames: 960 (20 ms) capture
// split into two 480-sample APM frames. The far stream fed to APM has the same
// timeline as the playback stream (tone during the speak window). The default
// delay_ms is a conservative 190 ms; the measured write->capture loopback is
// 81.2 ms at 20 ms/80 ms, and DelayAgnostic tracks the residual. ERLE is
// accumulated only while playback audio is actually arriving back in capture.
J cmd_aec(double seconds, int delay_ms, const std::string& mode) {
  const bool ptt_mode = mode == "ptt";
  const bool apm_off = mode == "off";
  HwCfg cfg; cfg.dev = "hw:0,0"; cfg.channels = 2;
  snd_pcm_t *c = nullptr, *p = nullptr; std::string err;
  J o = J::obj();
  int rc = open_pcm(&c, &p, cfg, &err);
  if (rc < 0) { o.set("error", J::str("open/configure: " + err)); return o; }
  DuplexResult r; r.channels = 2;
  snd_pcm_hw_params_t* h1; snd_pcm_hw_params_alloca(&h1);
  if (snd_pcm_hw_params_current(c, h1) == 0) { int d; snd_pcm_uframes_t pp = 0, bb = 0; snd_pcm_hw_params_get_period_size(h1, &pp, &d); snd_pcm_hw_params_get_buffer_size(h1, &bb); r.period = (unsigned)pp; r.buffer = (unsigned)bb; }
  webrtc::Config wcfg; wcfg.Set<webrtc::DelayAgnostic>(new webrtc::DelayAgnostic(true));
  wcfg.Set<webrtc::ExtendedFilter>(new webrtc::ExtendedFilter(true));
  webrtc::AudioProcessing* apm = webrtc::AudioProcessing::Create(wcfg);
  // Configure features before Initialize: APM 0.3.1 only wires modules enabled
  // at initialization; enabling after Initialize leaves AEC a no-op.
  int aec_enable = apm->echo_cancellation()->Enable(!apm_off);
  apm->echo_cancellation()->set_suppression_level(webrtc::EchoCancellation::kModerateSuppression);
  apm->echo_cancellation()->enable_delay_logging(true);
  apm->noise_suppression()->Enable(true); apm->noise_suppression()->set_level(webrtc::NoiseSuppression::kModerate);
  apm->gain_control()->Enable(true); apm->gain_control()->set_mode(webrtc::GainControl::kAdaptiveDigital);
  apm->gain_control()->set_target_level_dbfs(3);
  apm->high_pass_filter()->Enable(true);
  int init = apm->Initialize(kRate, kRate, kRate, webrtc::AudioProcessing::kMono, webrtc::AudioProcessing::kMono, webrtc::AudioProcessing::kMono);
  o.set("apm_init", J::num(init));
  apm->set_stream_delay_ms(delay_ms);
  o.set("aec_enable_rc", J::num(aec_enable)); o.set("stream_delay_ms", J::num(delay_ms));
  o.set("mode", J::str(mode)); o.set("ptt_mode", J::boolean(ptt_mode));
  std::vector<short> buf((size_t)r.period * 2, 0), cbuf((size_t)r.period * 2, 0);
  std::vector<float> far(480), near(480), out(480);
  std::vector<short> sil((size_t)r.period * 2, 0);
  std::vector<float> pm((size_t)r.period, 0.0f);
  if (prefill(p, r.period, 2, 4) != 0) { o.set("error", J::str("prefill failed")); return o; }
  snd_pcm_start(c);
  int nper = (int)std::lround(seconds * 1000.0 / 20.0);
  // Far-signal timeline must match what hits the speaker: silence before block
  // 'speak_start', tone for 'speak_len' blocks; APM sees the far frame on the same
  // 20ms tick it is written (with 'delay_ms' telling APM how long until capture).
  const int speak_start = ptt_mode ? 40 : 20;
  const int speak_len = 120;
  double echo_in = 0, echo_out = 0; int echo_n = 0;
  double sil_in = 0, sil_out = 0; int sil_n = 0;
  std::vector<double> erle_seg;
  int opus_min = 1 << 30, opus_max = 0; double opus_sum = 0; int opus_n = 0;
  int process_rc_bad = 0, out_nonzero = 0, first_process_rc = 0, first_reverse_rc = 0; double out_energy = 0, in_energy = 0; long out_count = 0;
  double ptt_talk_in = 0, ptt_talk_out = 0; int ptt_talk_n = 0;
  static OpusEncoder* enc = nullptr;
  if (!enc) { int e2 = 0; enc = opus_encoder_create(kRate, 1, OPUS_APPLICATION_VOIP, &e2); opus_encoder_ctl(enc, OPUS_SET_BITRATE(32000)); opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(5)); opus_encoder_ctl(enc, OPUS_SET_INBAND_FEC(1)); opus_encoder_ctl(enc, OPUS_SET_DTX(0)); }
  for (int i = 0; i < nper; ++i) {
    const bool speak = i >= speak_start && i < speak_start + speak_len;
    for (unsigned j = 0; j < r.period; ++j) {
      short v = 0;
      if (speak) { double x = std::sin(2 * M_PI * 1000.0 * (i * r.period + j) / (double)kRate) + 0.5 * std::sin(2 * M_PI * 1500.0 * (i * r.period + j) / (double)kRate); v = (short)(0.18 * x * 32767); }
      buf[j * 2] = v; buf[j * 2 + 1] = v;
    }
    int write_ok = 0;
    while (!write_ok) {
      int w = snd_pcm_writei(p, buf.data(), r.period);
      if (w == (int)r.period) write_ok = 1;
      else if (w == -EPIPE || w == -ESTRPIPE) { recover_stream(p, w, r, false); prefill(p, r.period, 2, 4); snd_pcm_start(p); }
      else break;
    }
    int n = 0; while (n < (int)r.period) { int got = snd_pcm_readi(c, cbuf.data() + (size_t)n * 2, r.period - n); if (got < 0) { recover_stream(c, got, r, true); snd_pcm_start(c); break; } n += got; }
    if (n < (int)r.period) continue;
    if (i == 0) o.set("first_capture_ms", J::num(std::round(nowMs())));
    double seg_in = 0, seg_out = 0; int seg_n = 0;
    for (int half = 0; half < 2; ++half) {
      for (int j = 0; j < 480; ++j) {
        near[j] = cbuf[(size_t)(half * 480 + j) * 2] / 32768.0;
        if (ptt_mode && i >= speak_start + speak_len + 10 && i < speak_start + speak_len + 60) near[j] += (float)(0.05 * std::sin(2 * M_PI * 500.0 * ((long)i * r.period + half * 480L + j) / (double)kRate));
        // Far-end stream as the browser would deliver it: tone during the same
        // far window, zero otherwise. APM's set_stream_delay_ms(delay_ms)
        // accounts for the time until this far frame is captured as echo.
        long idx = (long)i * r.period + half * 480L + j;
        long sidx0 = (long)speak_start * r.period; long sidx1 = (long)(speak_start + speak_len) * r.period;
        if (idx >= sidx0 && idx < sidx1) { long k = idx; far[j] = (float)(0.18 * (std::sin(2 * M_PI * 1000.0 * k / (double)kRate) + 0.5 * std::sin(2 * M_PI * 1500.0 * k / (double)kRate))); }
        else far[j] = 0.0f;
      }
      const float* fptr[1] = {far.data()}; const float* nptr[1] = {near.data()}; float* optr[1] = {out.data()};
      if (apm_off) { for (int j = 0; j < 480; ++j) out[j] = near[j]; }
      else { int rrc = apm->AnalyzeReverseStream(fptr, 480, kRate, webrtc::AudioProcessing::kMono); if (first_reverse_rc == 0 && rrc != 0) first_reverse_rc = rrc; apm->set_stream_delay_ms(delay_ms); int prc = apm->ProcessStream(nptr, 480, kRate, webrtc::AudioProcessing::kMono, kRate, webrtc::AudioProcessing::kMono, optr); if (prc != 0) { process_rc_bad++; if (first_process_rc == 0) first_process_rc = prc; } }
      for (int j = 0; j < 480; ++j) {
        pm[half * 480 + j] = out[j];
        if (out[j] != 0.0f) out_nonzero++;
        out_energy += (double)out[j] * out[j]; in_energy += (double)near[j] * near[j]; out_count++;
        double ni = near[j], no = out[j];
        // Accumulate ERLE only while the capture actually contains echo
        // (playback far window delayed by the measured loopback latency).
        long cidx = (long)i * r.period + half * 480L + j;
        // Window starts at the measured write->capture loopback lag (3898 samples = 81.2 ms
        // at 20 ms/80 ms) so the ERLE comparison is independent of the configured APM delay.
        long e0 = (long)speak_start * r.period + 3898, e1 = e0 + (long)speak_len * r.period;
        if (cidx >= e0 && cidx < e1) { echo_in += ni * ni; echo_out += no * no; echo_n++; seg_in += ni * ni; seg_out += no * no; seg_n++; }
        else if (cidx < speak_start * (long)r.period) { sil_in += ni * ni; sil_out += no * no; sil_n++; }
        if (ptt_mode && i >= speak_start + speak_len + 10 && i < speak_start + speak_len + 60) { ptt_talk_in += ni * ni; ptt_talk_out += no * no; ptt_talk_n++; }
      }
    }
    if (seg_n) erle_seg.push_back(dbRatio(std::sqrt(seg_in / seg_n), std::sqrt(seg_out / seg_n)));
    if (enc) {
      std::vector<unsigned char> pkt(4000);
      int bn = opus_encode_float(enc, pm.data(), 960, pkt.data(), (opus_int32)pkt.size());
      if (bn > 0) { opus_sum += bn; opus_n++; opus_min = std::min(opus_min, bn); opus_max = std::max(opus_max, bn); }
    }
  }
  double erle = dbRatio(std::sqrt(echo_in / (echo_n ? echo_n : 1)), std::sqrt(echo_out / (echo_n ? echo_n : 1)));
  o.set("erle_db", J::num(erle));
  { J s = J::arr(); double mn = 1e9, mx = -1e9; for (double v : erle_seg) { mn = std::min(mn, v); mx = std::max(mx, v); } s.add(J::num(erle_seg.empty() ? 0 : mn)); s.add(J::num(erle_seg.empty() ? 0 : mx)); o.set("erle_segment_db_minmax", std::move(s)); o.set("erle_segment_count", J::num(erle_seg.size())); o.set("erle_window_offset_ms", J::num(3898 / 48.0)); }
  o.set("echo_in_rms", J::num(std::sqrt(echo_in / (echo_n ? echo_n : 1))));
  o.set("echo_out_rms", J::num(std::sqrt(echo_out / (echo_n ? echo_n : 1))));
  o.set("silence_in_rms", J::num(std::sqrt(sil_in / (sil_n ? sil_n : 1))));
  o.set("silence_out_rms", J::num(std::sqrt(sil_out / (sil_n ? sil_n : 1))));
  int med = -1, sd = -1; apm->echo_cancellation()->GetDelayMetrics(&med, &sd);
  o.set("delay_median_ms", J::num(med)); o.set("delay_std_ms", J::num(sd));
  o.set("stream_has_echo", J::boolean(apm->echo_cancellation()->stream_has_echo()));
  o.set("process_rc_bad", J::num(process_rc_bad)); o.set("out_nonzero_samples", J::num(out_nonzero));
  o.set("first_process_rc", J::num(first_process_rc)); o.set("first_reverse_rc", J::num(first_reverse_rc));
  o.set("all_in_rms", J::num(std::sqrt(in_energy / (out_count ? out_count : 1)))); o.set("all_out_rms", J::num(std::sqrt(out_energy / (out_count ? out_count : 1))));
  if (ptt_mode) { o.set("local_talk_in_rms", J::num(std::sqrt(ptt_talk_in / (ptt_talk_n ? ptt_talk_n : 1)))); o.set("local_talk_out_rms", J::num(std::sqrt(ptt_talk_out / (ptt_talk_n ? ptt_talk_n : 1)))); o.set("local_talk_frames", J::num(ptt_talk_n)); }
  o.set("opus_packet_bytes_avg", J::num(opus_n ? opus_sum / opus_n : 0));
  o.set("opus_packet_bytes_min", J::num(opus_n ? opus_min : 0)); o.set("opus_packet_bytes_max", J::num(opus_n ? opus_max : 0));
  o.set("config", cfg_json(cfg, r));
  snd_pcm_drop(p); snd_pcm_drop(c); snd_pcm_close(p); snd_pcm_close(c);
  delete apm;
  return o;
}

// Cross-correlate a PRN noise burst played at block 'burst' against capture.
J cmd_latency(int period, int blocks) {
  HwCfg cfg; cfg.dev = "hw:0,0"; cfg.channels = 2; cfg.period = (unsigned)period;
  snd_pcm_t *c = nullptr, *p = nullptr; std::string err;
  J o = J::obj();
  int rc = open_pcm(&c, &p, cfg, &err);
  if (rc < 0) { o.set("error", J::str("open/configure: " + err)); return o; }
  DuplexResult r; r.channels = 2;
  snd_pcm_hw_params_t* h1; snd_pcm_hw_params_alloca(&h1);
  if (snd_pcm_hw_params_current(c, h1) == 0) { int d; snd_pcm_uframes_t pp = 0, bb = 0; snd_pcm_hw_params_get_period_size(h1, &pp, &d); snd_pcm_hw_params_get_buffer_size(h1, &bb); r.period = (unsigned)pp; r.buffer = (unsigned)bb; }
  std::vector<short> buf((size_t)r.period * 2), cbuf((size_t)r.period * 2), sil((size_t)r.period * 2, 0);
  std::vector<float> ref, cap;
  const int burst = 40; const int len = 40;
  if (prefill(p, r.period, 2, 4) != 0) { o.set("error", J::str("prefill failed")); return o; }
  snd_pcm_start(c);
  uint32_t s = 0x12345678u;
  for (int i = 0; i < blocks; ++i) {
    bool noise = i >= burst && i < burst + len;
    for (unsigned j = 0; j < r.period; ++j) {
      short v = 0;
      if (noise) { s = s * 1664525u + 1013904223u; double x = ((int)((s >> 8) & 0xffff) - 32768) / 32768.0; v = (short)(x * 0.3 * 32767.0); }
      buf[j * 2] = v; buf[j * 2 + 1] = v; ref.push_back((float)(v / 32768.0));
    }
    int w = snd_pcm_writei(p, buf.data(), r.period); (void)w;
    int n = 0; while (n < (int)r.period) { int got = snd_pcm_readi(c, cbuf.data() + (size_t)n * 2, r.period - n); if (got < 0) break; n += got; }
    for (unsigned j = 0; j < r.period; ++j) cap.push_back((float)(cbuf[j * 2] / 32768.0));
  }
  // Search lags up to 400ms; use full-resolution correlation over the burst.
  int a0 = burst * (int)r.period, a1 = (burst + len) * (int)r.period;
  int max_lag = std::min((int)cap.size() - a1, 400 * 48);
  double best = 0; int best_lag = 0;
  for (int lag = 0; lag <= max_lag; ++lag) {
    double num = 0, na = 0, nb = 0;
    for (int i = a0; i < a1; ++i) {
      if (i + lag >= (int)cap.size()) break;
      double x = ref[i], y = cap[i + lag]; num += x * y; na += x * x; nb += y * y;
    }
    double cc = std::fabs(num) / (std::sqrt(na * nb) + 1e-12);
    if (cc > best) { best = cc; best_lag = lag; }
  }
  o.set("config", cfg_json(cfg, r));
  o.set("lag_samples", J::num(best_lag)); o.set("lag_ms", J::num(best_lag / 48.0));
  o.set("correlation", J::num(best));
  o.set("burst_block", J::num(burst)); o.set("burst_len_blocks", J::num(len));
  o.set("note", J::str("PRN burst written to playback after 4-period silence prefill; lag from written sample to captured sample on left channel"));
  snd_pcm_drop(p); snd_pcm_drop(c); snd_pcm_close(p); snd_pcm_close(c);
  return o;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: audio_bench <hw|duplex|xrun|plughw|mixer|opus|aec|latency> ...\n"); return 2; }
  std::string cmd = argv[1]; J out;
  if (cmd == "hw") out = cmd_hw();
  else if (cmd == "duplex") {
    bool trace = false; double stall_c = 0.0, stall_p = 0.0;
    for (int i = 3; i < argc; ++i) { std::string a = argv[i]; if (a == "trace") trace = true; else if (a == "stall_c") stall_c = atof(argv[++i]); else if (a == "stall_p") stall_p = atof(argv[++i]); }
    out = cmd_duplex(argc > 2 ? atof(argv[2]) : 10.0, stall_c, stall_p, trace);
  }
  else if (cmd == "xrun") out = cmd_xrun(argc > 2 ? atof(argv[2]) : 5.0, argc > 3 ? atof(argv[3]) : 0.6, argc > 4 && std::string(argv[4]) == "capture");
  else if (cmd == "plughw") out = cmd_plughw(argc > 2 ? atoi(argv[2]) : 1, argc > 3 ? atof(argv[3]) : 3.0);
  else if (cmd == "mixer") out = cmd_mixer();
  else if (cmd == "opus") out = cmd_opus();
  else if (cmd == "aec") out = cmd_aec(argc > 2 ? atof(argv[2]) : 8.0, argc > 3 ? atoi(argv[3]) : 190, argc > 4 ? std::string(argv[4]) : std::string("full"));
  else if (cmd == "latency") out = cmd_latency(argc > 2 ? atoi(argv[2]) : 480, argc > 3 ? atoi(argv[3]) : 160);
  else { std::fprintf(stderr, "unknown command %s\n", cmd.c_str()); return 2; }
  std::fputs(out.dump().c_str(), stdout); std::fputs("\n", stdout);
  return 0;
}