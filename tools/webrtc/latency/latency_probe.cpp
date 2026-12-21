// Synthetic-delay latency probe for ticket 05 (latency acceptance seam).
//
// Minimal publisher used only to validate the latency measurement chain:
//   capture SOF (monotonic us) -> x264 encode -> optional post-encode delay
//   injection -> RTP send (90 kHz timestamp derived from capture) ->
//   Chromium rVFC rtpTimestamp -> expectedDisplayTime.
//
// The browser computes e2e = (expectedDisplayTime + offset) - capture_mono
// with offset = robot_mono_ms - browser_perf_ms from ping/pong on the
// av-control DataChannel. Each frame's timing tuple is sent over the same
// DataChannel (frame_time) so the browser can map rVFC rtpTimestamp back to
// the robot capture clock and compute delta_v_local / delta_align.
//
// This is a test harness, not the production AV node (ticket 21 owns that).
//
// Build (board), see README.md for the full command.
// CLI: --ws-port --http-port --web-root --results-dir --summary --width --height
//      --fps --bitrate --gop --inject-ms --schedule --ai-ms --seconds --name --bind
#include "latency_math.hpp"
#include "x264_encoder.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <rtc/rtc.hpp>
#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using json = nlohmann::json;
using namespace webrtc_bench;

namespace {

int64_t now_us() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop.store(true); }

struct Options {
  int ws_port = 8090;
  int http_port = 8091;
  std::string web_root = "./web";
  std::string results_dir = "/tmp/latency-results";
  std::string summary_json;
  int width = 640;
  int height = 360;
  int fps = 30;
  int bitrate_bps = 1500000;
  int gop = 30;
  int inject_ms = 0;
  // Stepped injection schedule "ms:seconds,ms:seconds,...". When set it
  // overrides --inject-ms per frame, so a single run measures several delay
  // levels against one clock-offset estimate.
  std::string schedule;
  int ai_ms = 160;
  double seconds = 40.0;
  std::string name = "probe";
  std::string bind_address = "0.0.0.0";
};

// ---------------------------------------------------------------------------
// Minimal HTTP/1.1 server: static viewer files and POST /result.
// ---------------------------------------------------------------------------
class HttpServer {
 public:
  using Handler = std::function<void(const std::string& method,
                                     const std::string& path,
                                     const std::string& body,
                                     std::string& content_type,
                                     std::string& response, int& status)>;
  HttpServer(int port, Handler handler) : port_(port), handler_(std::move(handler)) {}
  ~HttpServer() { stop(); }

  bool start() {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) return false;
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(port_));
    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
      return false;
    if (::listen(listen_fd_, 32) < 0) return false;
    running_ = true;
    thread_ = std::thread([this] { loop(); });
    return true;
  }

  void stop() {
    if (!running_.exchange(false)) return;
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
      listen_fd_ = -1;
    }
    if (thread_.joinable()) thread_.join();
    for (int i = 0; i < 200 && clients_.load() > 0; ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  static std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::string();
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
  }

 private:
  void loop() {
    while (running_) {
      sockaddr_in client{};
      socklen_t len = sizeof(client);
      int fd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&client), &len);
      if (fd < 0) break;
      clients_.fetch_add(1);
      std::thread([this, fd] {
        handleClient(fd);
        clients_.fetch_sub(1);
      }).detach();
    }
  }

  void handleClient(int fd) {
    timeval tv{5, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    std::string request;
    char buf[4096];
    size_t header_end = std::string::npos;
    while (header_end == std::string::npos) {
      const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
      if (n <= 0) { ::close(fd); return; }
      request.append(buf, static_cast<size_t>(n));
      header_end = request.find("\r\n\r\n");
      if (request.size() > 64 * 1024) break;
    }
    if (header_end == std::string::npos) { ::close(fd); return; }
    std::string head = request.substr(0, header_end);
    std::string body = request.substr(header_end + 4);
    std::istringstream hs(head);
    std::string method, target, version;
    hs >> method >> target >> version;
    size_t content_length = 0;
    std::string line;
    while (std::getline(hs, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      const std::string prefix = "Content-Length:";
      if (line.rfind(prefix, 0) == 0)
        content_length = static_cast<size_t>(std::atoll(line.substr(prefix.size()).c_str()));
    }
    while (body.size() < content_length) {
      const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
      if (n <= 0) break;
      body.append(buf, static_cast<size_t>(n));
    }
    if (body.size() > content_length) body.resize(content_length);
    std::string content_type = "text/plain";
    std::string response;
    int status = 200;
    handler_(method, target, body, content_type, response, status);
    std::ostringstream out;
    out << "HTTP/1.1 " << status << (status == 200 ? " OK" : " Error") << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << response.size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n" << response;
    const std::string raw = out.str();
    size_t sent = 0;
    while (sent < raw.size()) {
      const ssize_t n = ::send(fd, raw.data() + sent, raw.size() - sent, 0);
      if (n <= 0) break;
      sent += static_cast<size_t>(n);
    }
    ::close(fd);
  }

  int port_;
  Handler handler_;
  int listen_fd_ = -1;
  std::atomic<bool> running_{false};
  std::atomic<int> clients_{0};
  std::thread thread_;
};

// Extract the video m-line mid from a remote SDP.
std::string findVideoMid(const std::string& sdp) {
  std::istringstream iss(sdp);
  std::string line;
  bool in_video = false;
  std::string current_mid;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("m=", 0) == 0) {
      if (in_video && !current_mid.empty()) return current_mid;
      in_video = line.rfind("m=video", 0) == 0;
      current_mid.clear();
    } else if (in_video && line.rfind("a=mid:", 0) == 0) {
      current_mid = line.substr(6);
    }
  }
  return (in_video && !current_mid.empty()) ? current_mid : std::string();
}

// Pick an H.264 payload type from the offer, preferring 42e01f mode=1.
int pickH264PayloadType(const std::string& sdp) {
  std::istringstream iss(sdp);
  std::string line;
  int fallback = -1;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("a=rtpmap:", 0) != 0) continue;
    const size_t sp = line.find(' ');
    if (sp == std::string::npos) continue;
    const int pt = std::atoi(line.substr(9, sp - 9).c_str());
    if (line.find(" H264/90000", sp) == std::string::npos) continue;
    if (fallback < 0) fallback = pt;
    std::istringstream iss2(sdp);
    std::string l2;
    const std::string fmtp_prefix = "a=fmtp:" + std::to_string(pt) + " ";
    while (std::getline(iss2, l2)) {
      if (!l2.empty() && l2.back() == '\r') l2.pop_back();
      if (l2.rfind(fmtp_prefix, 0) == 0 &&
          l2.find("packetization-mode=1") != std::string::npos &&
          l2.find("profile-level-id=42e01f") != std::string::npos)
        return pt;
    }
  }
  return fallback;
}

struct Viewer {
  std::string id;
  std::shared_ptr<rtc::WebSocket> ws;
  std::shared_ptr<rtc::PeerConnection> pc;
  std::shared_ptr<rtc::Track> track;
  std::shared_ptr<rtc::DataChannel> dc;
  bool waiting_first_au = true;
  uint64_t frames_sent = 0;
};

class LatencyProbe {
 public:
  explicit LatencyProbe(Options opt) : opt_(std::move(opt)) {}
  ~LatencyProbe() { stop(); }

  bool start();
  void run();
  void stop();
  void writeSummary();

 private:
  void onWsClient(std::shared_ptr<rtc::WebSocket> ws);
  void onSignal(std::shared_ptr<Viewer> viewer, const std::string& text);
  void createPeerConnection(std::shared_ptr<Viewer> viewer, const std::string& offer);
  void handleControl(std::shared_ptr<Viewer> viewer, const std::string& text);
  void broadcastAu(const std::vector<uint8_t>& data, uint32_t rtp_ts, bool key);
  void senderLoop();
  void sendFrameTimes(uint32_t frame_id, uint32_t rtp_ts, int64_t capture_us,
                      int64_t encode_start_us, int64_t encode_done_us, int64_t send_us,
                      int inject_ms);
  void schedulePerception(uint32_t frame_id, int64_t capture_us);
  void perceptionLoop();
  void sendToViewers(const json& j);

  Options opt_;
  std::mutex mu_;
  std::map<std::string, std::shared_ptr<Viewer>> viewers_;
  int next_ssrc_ = 2000;
  std::unique_ptr<rtc::WebSocketServer> ws_server_;
  std::unique_ptr<HttpServer> http_server_;
  X264H264Encoder x264_;
  bool enc_open_ = false;
  bool need_idr_ = false;
  std::atomic<bool> running_{false};
  std::thread frame_thread_;
  std::thread percept_thread_;
  std::thread sender_thread_;
  std::mutex smu_;
  std::condition_variable scv_;
  struct PendingSend {
    std::vector<uint8_t> data;
    uint32_t rtp_ts = 0;
    uint32_t frame_id = 0;
    bool key = false;
    int inject_ms = 0;
    int64_t capture_us = 0;
    int64_t encode_start_us = 0;
    int64_t encode_done_us = 0;
    int64_t due_send_us = 0;
  };
  std::deque<PendingSend> pending_sends_;
  std::mutex pmu_;
  std::condition_variable pcv_;
  struct PendingPercept { int64_t due_us; uint32_t frame_id; int64_t capture_us; };
  std::deque<PendingPercept> pending_percepts_;
  std::vector<double> encode_us_;
  std::vector<double> capture_to_send_us_;
  std::vector<double> inject_actual_us_;
  std::map<int, std::vector<double>> inject_actual_by_ms_;
  std::vector<double> instrumentation_us_;
  std::vector<std::pair<int64_t, int>> schedule_bounds_ms_;  // (elapsed_ms, inject_ms)
  int injectForElapsedMs(int64_t elapsed_ms);
  uint64_t frames_encoded_ = 0;
  uint64_t frames_sent_ = 0;
  uint64_t perception_sent_ = 0;
  int64_t started_us_ = 0;
};

bool LatencyProbe::start() {
  if (!opt_.schedule.empty()) {
    // "0:20,50:20,100:20" -> [(0 ms, 0), (20000 ms, 50), (40000 ms, 100)]
    int64_t at_ms = 0;
    std::stringstream ss(opt_.schedule);
    std::string item;
    while (std::getline(ss, item, ',')) {
      const size_t colon = item.find(':');
      if (colon == std::string::npos) {
        std::fprintf(stderr, "bad --schedule item '%s'\n", item.c_str());
        return false;
      }
      const std::string inj_s = item.substr(0, colon);
      const std::string sec_s = item.substr(colon + 1);
      char* end = nullptr;
      const long inject_l = std::strtol(inj_s.c_str(), &end, 10);
      if (inj_s.empty() || *end != '\0' || inject_l < 0 || inject_l > 60000) {
        std::fprintf(stderr, "bad --schedule inject '%s'\n", inj_s.c_str());
        return false;
      }
      end = nullptr;
      const double seconds = std::strtod(sec_s.c_str(), &end);
      if (sec_s.empty() || *end != '\0' || !(seconds > 0.0)) {
        std::fprintf(stderr, "bad --schedule seconds '%s'\n", sec_s.c_str());
        return false;
      }
      schedule_bounds_ms_.push_back({at_ms, static_cast<int>(inject_l)});
      at_ms += static_cast<int64_t>(seconds * 1000.0);
    }
    opt_.inject_ms = schedule_bounds_ms_.empty() ? 0 : schedule_bounds_ms_.front().second;
  }
  rtc::WebSocketServerConfiguration wsc;
  wsc.port = static_cast<uint16_t>(opt_.ws_port);
  wsc.bindAddress = opt_.bind_address;
  ws_server_ = std::make_unique<rtc::WebSocketServer>(wsc);
  ws_server_->onClient([this](std::shared_ptr<rtc::WebSocket> ws) { onWsClient(ws); });

  http_server_ = std::make_unique<HttpServer>(
      opt_.http_port,
      [this](const std::string& method, const std::string& target,
             const std::string& body, std::string& content_type,
             std::string& response, int& status) {
        std::string path = target;
        const size_t q = path.find('?');
        if (q != std::string::npos) path = path.substr(0, q);
        if (method == "POST" && path == "/result") {
          content_type = "application/json";
          try {
            json j = json::parse(body);
            const std::string name = j.value("name", "result");
            if (name.empty() || name.size() > 128 || name.find("..") != std::string::npos ||
                name.find('/') != std::string::npos || name.find('\\') != std::string::npos) {
              status = 400;
              response = "{\"ok\":false,\"error\":\"bad name\"}";
              return;
            }
            std::ofstream out(opt_.results_dir + "/" + name + ".json");
            out << j.dump(2);
            response = "{\"ok\":true}";
          } catch (const std::exception& e) {
            status = 400;
            response = std::string("{\"ok\":false,\"error\":\"") + e.what() + "\"}";
          }
          return;
        }
        if (method != "GET") { status = 404; response = "not found"; return; }
        std::string file = path == "/" ? "/viewer.html" : path;
        if (file.find("..") != std::string::npos) { status = 403; response = "forbidden"; return; }
        response = HttpServer::readFile(opt_.web_root + file);
        if (response.empty()) { status = 404; response = "not found"; return; }
        if (file.size() >= 5 && file.compare(file.size() - 5, 5, ".html") == 0)
          content_type = "text/html; charset=utf-8";
      });
  if (!http_server_->start()) {
    std::fprintf(stderr, "HTTP server failed on port %d\n", opt_.http_port);
    return false;
  }

  X264EncoderConfig c;
  c.width = opt_.width;
  c.height = opt_.height;
  c.fps = opt_.fps;
  c.bitrate_bps = opt_.bitrate_bps;
  c.gop = opt_.gop;
  std::string err;
  if (!x264_.open(c, &err)) {
    std::fprintf(stderr, "x264 open failed: %s\n", err.c_str());
    return false;
  }
  enc_open_ = true;
  running_ = true;
  percept_thread_ = std::thread([this] { perceptionLoop(); });
  sender_thread_ = std::thread([this] { senderLoop(); });
  frame_thread_ = std::thread([this] { run(); });
  std::printf("latency_probe: %dx%d@%d inject=%dms ai=%dms ws=%d http=%d\n",
              opt_.width, opt_.height, opt_.fps, opt_.inject_ms, opt_.ai_ms,
              opt_.ws_port, opt_.http_port);
  std::fflush(stdout);
  return true;
}

void LatencyProbe::onWsClient(std::shared_ptr<rtc::WebSocket> ws) {
  std::fprintf(stderr, "ws client connected\n");
  auto viewer = std::make_shared<Viewer>();
  viewer->ws = ws;
  ws->onMessage([this, viewer](rtc::message_variant data) {
    if (auto s = std::get_if<std::string>(&data)) onSignal(viewer, *s);
  });
  ws->onClosed([this, viewer]() {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = viewers_.find(viewer->id);
    if (it != viewers_.end() && it->second == viewer) viewers_.erase(it);
  });
}

void LatencyProbe::onSignal(std::shared_ptr<Viewer> viewer, const std::string& text) {
  json msg;
  try { msg = json::parse(text); } catch (...) { return; }
  const std::string type = msg.value("type", "");
  auto send_to = [&](const json& j) {
    if (viewer->ws && viewer->ws->isOpen()) viewer->ws->send(j.dump());
  };
  std::fprintf(stderr, "signal type=%s\n", type.c_str());
  if (type == "hello") {
    viewer->id = msg.value("id", "v" + std::to_string(now_us() % 100000));
    { std::lock_guard<std::mutex> lock(mu_); viewers_[viewer->id] = viewer; }
    send_to(json{{"type", "hello_ack"}, {"accepted", true}, {"id", viewer->id}});
    return;
  }
  if (type == "offer") {
    try { createPeerConnection(viewer, msg.value("description", "")); }
    catch (const std::exception& e) { send_to(json{{"type", "error"}, {"message", e.what()}}); }
    return;
  }
  if (type == "candidate") {
    if (!viewer->pc) return;
    try { viewer->pc->addRemoteCandidate(rtc::Candidate(msg.value("candidate", ""), msg.value("mid", ""))); }
    catch (...) {}
    return;
  }
}

void LatencyProbe::createPeerConnection(std::shared_ptr<Viewer> viewer,
                                        const std::string& offer_sdp) {
  const std::string video_mid = findVideoMid(offer_sdp);
  if (video_mid.empty()) throw std::runtime_error("no video m-line");
  const int pt = pickH264PayloadType(offer_sdp);
  if (pt < 0) throw std::runtime_error("no H.264 payload type");
  rtc::Configuration cfg;
  cfg.enableIceTcp = false;
  auto pc = std::make_shared<rtc::PeerConnection>(cfg);
  int ssrc = 0;
  { std::lock_guard<std::mutex> lock(mu_); ssrc = next_ssrc_++; }
  const std::string cname = "probe_" + std::to_string(ssrc);
  const std::string msid = "stream_" + viewer->id;
  rtc::Description::Video media(video_mid, rtc::Description::Direction::SendOnly);
  media.addH264Codec(pt, "profile-level-id=42e01f;packetization-mode=1;level-asymmetry-allowed=1");
  media.addSSRC(ssrc, cname, msid, cname);
  auto track = pc->addTrack(media);
  auto rtp_config = std::make_shared<rtc::RtpPacketizationConfig>(
      ssrc, cname, pt, rtc::H264RtpPacketizer::ClockRate);
  auto packetizer = std::make_shared<rtc::H264RtpPacketizer>(
      rtc::NalUnit::Separator::StartSequence, rtp_config);
  packetizer->addToChain(std::make_shared<rtc::RtcpSrReporter>(rtp_config));
  packetizer->addToChain(std::make_shared<rtc::RtcpNackResponder>());
  std::weak_ptr<Viewer> weak_viewer = viewer;
  packetizer->addToChain(std::make_shared<rtc::PliHandler>([this, weak_viewer, pc]() {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (v->pc == pc) need_idr_ = true;
  }));
  track->setMediaHandler(packetizer);
  pc->onLocalDescription([this, weak_viewer, pc](rtc::Description d) {
    auto v = weak_viewer.lock();
    if (!v || !v->ws || !v->ws->isOpen()) return;
    v->ws->send(json{{"type", d.typeString()}, {"description", std::string(d)}}.dump());
  });
  pc->onLocalCandidate([this, weak_viewer, pc](rtc::Candidate c) {
    auto v = weak_viewer.lock();
    if (!v || !v->ws || !v->ws->isOpen()) return;
    v->ws->send(json{{"type", "candidate"}, {"candidate", std::string(c)}, {"mid", c.mid()}}.dump());
  });
  track->onOpen([this, weak_viewer, pc]() {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (v->pc == pc) { v->waiting_first_au = true; need_idr_ = true; }
  });
  pc->onDataChannel([this, weak_viewer, pc](std::shared_ptr<rtc::DataChannel> dc) {
    std::fprintf(stderr, "datachannel open\n");
    auto v = weak_viewer.lock();
    if (!v) return;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (v->pc == pc) v->dc = dc;
    }
    dc->onMessage([this, weak_viewer, dc](rtc::message_variant data) {
      auto v = weak_viewer.lock();
      if (!v) return;
      if (auto s = std::get_if<std::string>(&data)) handleControl(v, *s);
    });
  });
  {
    std::lock_guard<std::mutex> lock(mu_);
    viewer->pc = pc;
    viewer->track = track;
  }
  pc->setRemoteDescription(rtc::Description(offer_sdp, "offer"));
}

void LatencyProbe::handleControl(std::shared_ptr<Viewer> viewer, const std::string& text) {
  json msg;
  try { msg = json::parse(text); } catch (...) { return; }
  if (msg.value("type", "") != "ping") return;
  json pong = {{"type", "pong"}, {"t0", msg.value("t0", 0.0)},
               {"t1", static_cast<double>(now_us()) / 1000.0}};
  if (viewer->dc && viewer->dc->isOpen()) {
    try { viewer->dc->send(pong.dump()); } catch (...) {}
  }
}

void LatencyProbe::sendToViewers(const json& j) {
  std::vector<std::shared_ptr<rtc::DataChannel>> dcs;
  {
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& kv : viewers_) if (kv.second->dc) dcs.push_back(kv.second->dc);
  }
  const std::string s = j.dump();
  for (auto& dc : dcs) {
    if (dc && dc->isOpen()) { try { dc->send(s); } catch (...) {} }
  }
}

void LatencyProbe::broadcastAu(const std::vector<uint8_t>& data, uint32_t rtp_ts, bool key) {
  std::vector<std::shared_ptr<Viewer>> targets;
  {
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& kv : viewers_) targets.push_back(kv.second);
  }
  for (auto& v : targets) {
    std::shared_ptr<rtc::Track> track;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (v->waiting_first_au) {
        if (!key) continue;
        v->waiting_first_au = false;
      }
      track = v->track;
    }
    if (!track || !track->isOpen()) continue;
    try {
      track->sendFrame(reinterpret_cast<const std::byte*>(data.data()), data.size(),
                       rtc::FrameInfo(rtp_ts));
      v->frames_sent++;
    } catch (const std::exception& e) {
      std::fprintf(stderr, "sendFrame failed: %s\n", e.what());
    }
  }
}

void LatencyProbe::sendFrameTimes(uint32_t frame_id, uint32_t rtp_ts, int64_t capture_us,
                                  int64_t encode_start_us, int64_t encode_done_us,
                                  int64_t send_us, int inject_ms) {
  sendToViewers(json{{"type", "frame_time"}, {"f", frame_id}, {"rtp", rtp_ts},
                     {"c", capture_us}, {"e0", encode_start_us},
                     {"e1", encode_done_us}, {"s", send_us}, {"inj", inject_ms}});
}

void LatencyProbe::schedulePerception(uint32_t frame_id, int64_t capture_us) {
  if (opt_.ai_ms <= 0) return;
  // Deterministic 0..19 ms jitter on the AI branch completion.
  const uint32_t jitter_ms = ((frame_id * 2654435761u) >> 24) % 20u;
  PendingPercept p;
  p.due_us = capture_us + static_cast<int64_t>(opt_.ai_ms + jitter_ms) * 1000;
  p.frame_id = frame_id;
  p.capture_us = capture_us;
  {
    std::lock_guard<std::mutex> lock(pmu_);
    pending_percepts_.push_back(p);
  }
  pcv_.notify_one();
}

void LatencyProbe::perceptionLoop() {
  while (!g_stop.load()) {
    PendingPercept p;
    {
      std::unique_lock<std::mutex> lock(pmu_);
      pcv_.wait(lock, [this] { return g_stop.load() || !pending_percepts_.empty(); });
      if (g_stop.load()) break;
      p = pending_percepts_.front();
      const int64_t now = now_us();
      if (p.due_us > now) {
        pcv_.wait_for(lock, std::chrono::microseconds(p.due_us - now));
        continue;
      }
      pending_percepts_.pop_front();
    }
    const int64_t done_us = now_us();
    sendToViewers(json{{"type", "perception"}, {"f", p.frame_id},
                       {"c", p.capture_us}, {"d", done_us}});
    perception_sent_++;
  }
}

int LatencyProbe::injectForElapsedMs(int64_t elapsed_ms) {
  if (schedule_bounds_ms_.empty()) return opt_.inject_ms;
  int inject = schedule_bounds_ms_.front().second;
  for (const auto& bound : schedule_bounds_ms_) {
    if (elapsed_ms >= bound.first) inject = bound.second;
  }
  return inject;
}

void LatencyProbe::senderLoop() {
  while (!g_stop.load()) {
    PendingSend ps;
    {
      std::unique_lock<std::mutex> lock(smu_);
      scv_.wait(lock, [this] { return g_stop.load() || !pending_sends_.empty(); });
      if (g_stop.load()) break;
      const int64_t now = now_us();
      if (pending_sends_.front().due_send_us > now) {
        scv_.wait_for(lock, std::chrono::microseconds(pending_sends_.front().due_send_us - now));
        continue;
      }
      ps = std::move(pending_sends_.front());
      pending_sends_.pop_front();
    }
    const int64_t hook_start = now_us();
    broadcastAu(ps.data, ps.rtp_ts, ps.key);
    const int64_t send_us = now_us();
    sendFrameTimes(ps.frame_id, ps.rtp_ts, ps.capture_us, ps.encode_start_us,
                   ps.encode_done_us, send_us, ps.inject_ms);
    instrumentation_us_.push_back(static_cast<double>(now_us() - hook_start));
    if (ps.inject_ms > 0) {
      const double actual = static_cast<double>(send_us - ps.encode_done_us);
      inject_actual_us_.push_back(actual);
      inject_actual_by_ms_[ps.inject_ms].push_back(actual);
    }
    capture_to_send_us_.push_back(static_cast<double>(send_us - ps.capture_us));
    frames_sent_++;
  }
}

void LatencyProbe::run() {
  // The schedule is relative to the first frame, not to server startup.
  started_us_ = now_us();
  const int64_t start_us = started_us_;
  const int64_t end_us = opt_.seconds > 0 ? start_us + static_cast<int64_t>(opt_.seconds * 1e6) : 0;
  int64_t next_us = start_us;
  int64_t frame_index = 0;
  while (!g_stop.load() && !(end_us > 0 && now_us() >= end_us)) {
    const int64_t now = now_us();
    if (now < next_us) {
      std::this_thread::sleep_for(std::chrono::microseconds(std::min<int64_t>(next_us - now, 2000)));
      continue;
    }
    const int64_t instr_start = now_us();
    const int64_t capture_us = instr_start;
    bool want_idr = false;
    { std::lock_guard<std::mutex> lock(mu_); want_idr = need_idr_; need_idr_ = false; }
    if (frame_index > 0 && frame_index % opt_.gop == 0) want_idr = true;
    if (want_idr) x264_.requestIdr();
    const int64_t encode_start = now_us();
    int64_t encode_done = 0;
    bool produced = false;
    bool key = false;
    std::vector<uint8_t> au_data;
    x264_.putFrame(frame_index, capture_us - started_us_,
                   [&](const uint8_t* data, size_t size, int64_t, bool is_key) {
                     encode_done = now_us();
                     au_data.assign(data, data + size);
                     key = is_key;
                     produced = true;
                   },
                   nullptr);
    ++frame_index;
    if (produced) {
      const int64_t encode_end = encode_done;
      const int64_t hook_start = now_us();
      PendingSend ps;
      ps.data = std::move(au_data);
      ps.rtp_ts = latency_math::rtpFromUs(static_cast<uint64_t>(capture_us));
      ps.frame_id = static_cast<uint32_t>(frame_index);
      ps.key = key;
      ps.capture_us = capture_us;
      ps.encode_start_us = encode_start;
      ps.encode_done_us = encode_end;
      ps.inject_ms = injectForElapsedMs((capture_us - started_us_) / 1000);
      ps.due_send_us = encode_end + static_cast<int64_t>(ps.inject_ms) * 1000;
      {
        std::lock_guard<std::mutex> lock(smu_);
        pending_sends_.push_back(std::move(ps));
      }
      scv_.notify_one();
      encode_us_.push_back(static_cast<double>(encode_end - encode_start));
      instrumentation_us_.push_back(static_cast<double>(now_us() - hook_start));
      schedulePerception(static_cast<uint32_t>(frame_index), capture_us);
      frames_encoded_++;
    }
    (void)instr_start;
    next_us += 1000000LL / std::max(1, opt_.fps);
    if (next_us < now_us() - 200000) next_us = now_us() + 1000000LL / std::max(1, opt_.fps);
  }
}

void LatencyProbe::stop() {
  if (!running_.exchange(false)) return;
  g_stop.store(true);
  pcv_.notify_all();
  scv_.notify_all();
  if (frame_thread_.joinable()) frame_thread_.join();
  if (sender_thread_.joinable()) sender_thread_.join();
  if (percept_thread_.joinable()) percept_thread_.join();
  {
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& kv : viewers_) {
      if (kv.second->pc) { try { kv.second->pc->close(); } catch (...) {} }
    }
    viewers_.clear();
  }
  if (ws_server_) { try { ws_server_->stop(); } catch (...) {} }
  if (http_server_) http_server_->stop();
  if (enc_open_) x264_.close();
}

static json statsJson(std::vector<double> v) {
  json j;
  j["n"] = v.size();
  if (v.empty()) return j;
  std::sort(v.begin(), v.end());
  double sum = 0;
  for (double x : v) sum += x;
  j["mean"] = sum / v.size();
  j["p50"] = latency_math::percentile(v, 0.50);
  j["p95"] = latency_math::percentile(v, 0.95);
  j["min"] = v.front();
  j["max"] = v.back();
  return j;
}

void LatencyProbe::writeSummary() {
  json j;
  j["schema"] = "latency-probe-v1";
  j["name"] = opt_.name;
  j["inject_ms"] = opt_.inject_ms;
  if (!opt_.schedule.empty()) j["schedule_spec"] = opt_.schedule;
  j["ai_ms"] = opt_.ai_ms;
  j["width"] = opt_.width;
  j["height"] = opt_.height;
  j["fps"] = opt_.fps;
  j["seconds"] = opt_.seconds;
  j["frames_encoded"] = frames_encoded_;
  j["frames_sent"] = frames_sent_;
  j["perception_sent"] = perception_sent_;
  j["encode_us"] = statsJson(encode_us_);
  j["capture_to_send_us"] = statsJson(capture_to_send_us_);
  j["inject_actual_us"] = statsJson(inject_actual_us_);
  if (!schedule_bounds_ms_.empty()) {
    json sched = json::array();
    for (size_t i = 0; i < schedule_bounds_ms_.size(); ++i) {
      const int64_t from_ms = schedule_bounds_ms_[i].first;
      const int inject = schedule_bounds_ms_[i].second;
      json step;
      step["segment"] = i;
      step["from_ms"] = from_ms;
      step["inject_ms"] = inject;
      auto it = inject_actual_by_ms_.find(inject);
      step["inject_actual_us"] = it == inject_actual_by_ms_.end() ? json() : statsJson(it->second);
      sched.push_back(step);
    }
    j["schedule"] = sched;
  }
  j["instrumentation_us"] = statsJson(instrumentation_us_);
  const std::string text = j.dump(2);
  if (!opt_.summary_json.empty()) {
    std::ofstream out(opt_.summary_json);
    out << text;
  }
  std::printf("%s\n", text.c_str());
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--ws-port") opt.ws_port = std::atoi(next());
    else if (a == "--http-port") opt.http_port = std::atoi(next());
    else if (a == "--web-root") opt.web_root = next();
    else if (a == "--results-dir") opt.results_dir = next();
    else if (a == "--summary") opt.summary_json = next();
    else if (a == "--width") opt.width = std::atoi(next());
    else if (a == "--height") opt.height = std::atoi(next());
    else if (a == "--fps") opt.fps = std::atoi(next());
    else if (a == "--bitrate") opt.bitrate_bps = std::atoi(next());
    else if (a == "--gop") opt.gop = std::atoi(next());
    else if (a == "--inject-ms") opt.inject_ms = std::atoi(next());
    else if (a == "--schedule") opt.schedule = next();
    else if (a == "--ai-ms") opt.ai_ms = std::atoi(next());
    else if (a == "--seconds") opt.seconds = std::atof(next());
    else if (a == "--name") opt.name = next();
    else if (a == "--bind") opt.bind_address = next();
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  rtc::InitLogger(rtc::LogLevel::Warning);
  LatencyProbe probe(opt);
  if (!probe.start()) return 1;
  const int64_t end = now_us() + static_cast<int64_t>(opt.seconds * 1e6);
  while (!g_stop.load() && now_us() < end)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  probe.stop();
  probe.writeSummary();
  return 0;
}
