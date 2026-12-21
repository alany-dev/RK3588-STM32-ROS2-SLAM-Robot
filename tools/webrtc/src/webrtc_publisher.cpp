// WebRTC video publisher and benchmark harness for the RK3588 robot link.
//
// Ticket 04 deliverable. One H.264 encoder (MPP hardware, or libx264 software
// fallback) feeds up to four browser viewers over libdatachannel 0.24.1.
// Includes:
//   - WebSocket signaling server + tiny static HTTP server (viewer page,
//     /result, /status)
//   - per-viewer PeerConnection, H.264 packetizer, SR/NACK/PLI handling
//   - new-viewer and PLI -> IDR, viewer disconnect does not touch the encoder
//   - av-control DataChannel with browser e2e reports -> AdaptiveQualityController
//     -> in-place MPP reconfigure (five-level ladder, ticket 08 table)
//   - benchmark summary JSON with encoder latency, send queue, bitrate/fps,
//     viewer and quality events
//   - explicit ICE restart attempt on an existing PeerConnection; libdatachannel
//     0.24.1/libjuice rejects it, reported as such; the viewer page then does
//     the supported fallback (full PeerConnection rebuild + IDR)
//
// Build (board, RK3588), one command line per binary:
//   g++ -std=c++17 -O2 -Wall -I/home/cat/local/include -o webrtc_publisher webrtc_publisher.cpp quality_ladder.cpp -L/home/cat/local/lib -Wl,-rpath,/home/cat/local/lib -ldatachannel -lrockchip_mpp -lpthread
// For the libx264 fallback add libavcodec/libavutil:
//   $(PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig pkg-config --cflags --libs libavcodec libavutil)
#include "mpp_encoder.hpp"
#include "quality_ladder.hpp"
#include "x264_encoder.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <rtc/rtc.hpp>

#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using json = nlohmann::json;
using namespace webrtc_bench;

namespace {

constexpr int kMaxRemoteCandidatesPerPeer = 12;
std::atomic<bool> g_stop{false};

int64_t mono_ms() { return now_us() / 1000; }

VideoParams parseVideoParams(const json& msg, const VideoParams& defaults) {
  VideoParams p;
  p.width = msg.value("width", defaults.width);
  p.height = msg.value("height", defaults.height);
  p.fps = msg.value("fps", defaults.fps);
  p.bitrate_bps = msg.value("bitrate", defaults.bitrate_bps);
  return p;
}

E2eReport parseE2eReport(const json& msg) {
  E2eReport r;
  r.loss_percent = msg.value("packetLoss", 0.0) * 100.0;
  r.rtt_ms = msg.value("rtt", 0.0);
  r.jitter_buffer_ms = msg.value("jitterBuffer", 0.0);
  r.video_buffer_ms = msg.value("videoBuffer", 0.0);
  r.total_playback_ms = msg.value("totalPlayback", 0.0);
  r.decode_ms = msg.value("decode", 0.0);
  r.fps = msg.value("fps", 0.0);
  r.frames_decoded = msg.value("framesDecoded", 0ull);
  r.frames_dropped = msg.value("framesDropped", 0ull);
  return r;
}

struct Options {
  int ws_port = 8080;
  int http_port = 8081;
  std::string web_root = "../web";
  std::string results_dir = "/tmp/webrtc-results";
  std::string encoder = "mpp";  // "mpp" | "x264"
  std::string bind_address = "0.0.0.0";
  std::string summary_json;
  int width = 1536;
  int height = 864;
  int fps = 30;
  int bitrate_bps = 4000000;
  int gop = 30;
  int max_viewers = 4;
  double seconds = 0.0;  // 0 = run until signal
  bool low_delay_split = true;
  bool adaptive = true;
  int max_queue_bytes = 4 * 1024 * 1024;
};

// Parse "candidate:..." the same way the reference publisher does: keep only
// UDP component-1 candidates with real addresses (no mDNS). libjuice keeps at
// most 20 remote candidates per peer; leave room for peer-reflexive ones.
bool parseUsableRemoteCandidate(const std::string& sdp, std::string* key_out) {
  std::istringstream iss(sdp);
  std::string prefix, transport, addr, typ_keyword, type;
  int component = 0, port = 0;
  unsigned long priority = 0;
  if (!(iss >> prefix >> component >> transport >> priority >> addr >> port))
    return false;
  if (prefix.rfind("candidate:", 0) != 0) return false;
  if (!(iss >> typ_keyword) || typ_keyword != "typ") return false;
  if (!(iss >> type)) return false;
  if (component != 1 || transport != "udp") return false;
  if (addr.size() >= 6 && addr.compare(addr.size() - 6, 6, ".local") == 0)
    return false;
  if (type != "host" && type != "srflx" && type != "prflx" && type != "relay")
    return false;
  if (key_out) *key_out = addr + ":" + std::to_string(port);
  return true;
}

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

// Pick an H.264 payload type from the offer: prefer 42e01f packetization-mode=1
// (constrained baseline), otherwise any H.264 packetization-mode=1.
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
    // Look at the fmtp line for this payload type in the same offer.
    std::istringstream iss2(sdp);
    std::string l2;
    const std::string fmtp_prefix = "a=fmtp:" + std::to_string(pt) + " ";
    while (std::getline(iss2, l2)) {
      if (!l2.empty() && l2.back() == '\r') l2.pop_back();
      if (l2.rfind(fmtp_prefix, 0) == 0 &&
          l2.find("packetization-mode=1") != std::string::npos &&
          l2.find("profile-level-id=42e01f") != std::string::npos) {
        return pt;
      }
    }
  }
  return fallback;
}

// ---------------------------------------------------------------------------
// Minimal HTTP/1.1 server: static viewer files, POST /result, GET /status.
// ---------------------------------------------------------------------------
class HttpServer {
 public:
  using Handler = std::function<void(const std::string& method,
                                     const std::string& path,
                                     const std::string& body,
                                     std::string& content_type,
                                     std::string& response, int& status)>;
  HttpServer(int port, Handler handler)
      : port_(port), handler_(std::move(handler)) {}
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
    // Detached client threads hold this->handler_; let them finish before the
    // HttpServer (and the Publisher that owns the handler) goes away.
    for (int i = 0; i < 200 && clients_.load() > 0; ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  int port() const { return port_; }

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
      if (n <= 0) {
        ::close(fd);
        return;
      }
      request.append(buf, static_cast<size_t>(n));
      header_end = request.find("\r\n\r\n");
      if (request.size() > 64 * 1024) break;
    }
    if (header_end == std::string::npos) {
      ::close(fd);
      return;
    }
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
        << "Connection: close\r\n\r\n"
        << response;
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

// ---------------------------------------------------------------------------
// Publisher
// ---------------------------------------------------------------------------
struct Viewer {
  std::string id;
  std::string role = "secondary";
  std::shared_ptr<rtc::WebSocket> ws;
  std::shared_ptr<rtc::PeerConnection> pc;
  std::shared_ptr<rtc::Track> track;
  std::shared_ptr<rtc::DataChannel> dc;
  bool accepted = false;
  bool connected = false;
  bool waiting_first_au = false;
  int64_t join_ms = 0;
  int64_t track_open_ms = -1;
  int64_t first_au_ms = -1;
  bool first_au_key = false;
  uint64_t frames_sent = 0;
  uint64_t keyframes_sent = 0;
  uint64_t bytes_sent = 0;
  uint64_t dropped_frames = 0;
  uint64_t pli_count = 0;
  int64_t pli_ms = -1;
  int64_t idr_after_pli_ms = -1;
  int64_t last_key_au_ms = -1;
  size_t max_buffered = 0;
  uint64_t reports_received = 0;
  uint64_t reconnects = 0;
  bool has_last_report = false;
  bool has_last_dropped = false;
  uint64_t last_frames_dropped = 0;
  json last_report;
  std::set<std::string> remote_candidate_keys;
  int64_t removed_ms = -1;
  std::string remove_reason;
};

class Publisher {
 public:
  explicit Publisher(Options opt) : opt_(std::move(opt)) {}
  ~Publisher() { stop(); }

  bool start();
  void run();
  void stop();
  void writeSummary();
  json statusJson();
  bool running() const { return running_.load(); }
  void requestStop() { stop_requested_.store(true); }

 private:
  // signaling
  void onWsClient(std::shared_ptr<rtc::WebSocket> ws);
  void onSignalMessage(std::shared_ptr<Viewer> viewer, const std::string& text);
  void createPeerConnection(std::shared_ptr<Viewer> viewer,
                            const std::string& offer_sdp);
  void removeViewer(const std::string& id, const std::string& reason,
                    bool close_ws);
  void handleControl(std::shared_ptr<Viewer> viewer, const std::string& text);

  // pipeline
  bool openEncoder();
  void applyPendingReconfig();
  void drainAndBroadcast();
  void broadcastAu(const EncodedAccessUnit& au);
  void controllerLoop();

  Options opt_;
  std::mutex mu_;
  std::map<std::string, std::shared_ptr<Viewer>> viewers_;
  std::vector<std::shared_ptr<Viewer>> archived_;
  std::string primary_id_;
  int next_viewer_num_ = 0;
  int next_ssrc_ = 1000;

  std::unique_ptr<rtc::WebSocketServer> ws_server_;
  std::unique_ptr<HttpServer> http_server_;

  // encoder
  std::string enc_kind_;
  MppH264Encoder mpp_;
  X264H264Encoder x264_;
  bool enc_open_ = false;
  int cur_width_ = 0, cur_height_ = 0, cur_fps_ = 0, cur_bitrate_ = 0;
  std::deque<EncodedAccessUnit> pending_aus_;
  std::vector<double> encode_latencies_us_;
  uint64_t frames_encoded_ = 0;
  uint64_t aus_encoded_ = 0;
  uint64_t key_aus_ = 0;
  uint64_t bytes_encoded_ = 0;
  uint64_t dropped_puts_ = 0;
  int64_t pipeline_start_us_ = 0;
  int64_t first_packet_us_ = -1;
  int64_t first_idr_us_ = -1;
  int64_t last_au_pts_us_ = -1;

  bool need_idr_ = false;
  uint64_t idr_requests_ = 0;
  uint64_t pli_received_ = 0;
  uint64_t new_viewer_idr_ = 0;
  uint64_t reconfig_idr_ = 0;
  uint64_t gop_idr_ = 0;

  // adaptive
  std::unique_ptr<AdaptiveQualityController> controller_;
  std::thread controller_thread_;
  std::atomic<bool> running_{false};
  bool pending_reconfig_ = false;
  VideoParams pending_params_;
  int64_t last_reconfig_ms_ = -1;
  std::vector<json> ice_restart_attempts_;
  std::vector<json> results_;
  std::vector<std::string> log_lines_;

  // stats
  uint64_t send_queue_samples_ = 0;
  uint64_t send_queue_sum_ = 0;
  size_t send_queue_max_ = 0;

  int64_t started_ms_ = 0;
  int64_t stopped_ms_ = 0;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> stop_done_{false};
};

bool Publisher::start() {
  started_ms_ = mono_ms();
  enc_kind_ = opt_.encoder;
  cur_width_ = opt_.width;
  cur_height_ = opt_.height;
  cur_fps_ = opt_.fps;
  cur_bitrate_ = opt_.bitrate_bps;

  // WebSocket signaling server.
  rtc::WebSocketServerConfiguration wsc;
  wsc.port = static_cast<uint16_t>(opt_.ws_port);
  wsc.bindAddress = opt_.bind_address;
  ws_server_ = std::make_unique<rtc::WebSocketServer>(wsc);
  ws_server_->onClient([this](std::shared_ptr<rtc::WebSocket> ws) {
    onWsClient(ws);
  });

  // HTTP server: static files + result/status endpoints.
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
            {
              std::lock_guard<std::mutex> lock(mu_);
              results_.push_back(j);
              const std::string name = j.value("name", "result");
              const std::string file =
                  opt_.results_dir + "/" + name + ".json";
              std::ofstream out(file);
              out << j.dump(2);
            }
            response = "{\"ok\":true}";
          } catch (const std::exception& e) {
            status = 400;
            response = std::string("{\"ok\":false,\"error\":\"") + e.what() + "\"}";
          }
          return;
        }
        if (method == "GET" && path == "/status") {
          content_type = "application/json";
          response = statusJson().dump();
          return;
        }
        if (method != "GET") {
          status = 404;
          response = "not found";
          return;
        }
        std::string file = path == "/" ? "/viewer.html" : path;
        if (file.find("..") != std::string::npos) {
          status = 403;
          response = "forbidden";
          return;
        }
        const std::string full = opt_.web_root + file;
        response = HttpServer::readFile(full);
        if (response.empty()) {
          status = 404;
          response = "not found";
          return;
        }
        if (file.size() >= 5 && file.compare(file.size() - 5, 5, ".html") == 0)
          content_type = "text/html; charset=utf-8";
        else if (file.size() >= 3 && file.compare(file.size() - 3, 3, ".js") == 0)
          content_type = "application/javascript";
        else if (file.size() >= 4 && file.compare(file.size() - 4, 4, ".css") == 0)
          content_type = "text/css";
      });
  if (!http_server_->start()) {
    std::fprintf(stderr, "HTTP server failed to start on port %d\n", opt_.http_port);
    return false;
  }

  if (!openEncoder()) return false;

  if (opt_.adaptive) {
    AdaptiveConfig cfg;
    VideoParams baseline{cur_width_, cur_height_, cur_fps_, cur_bitrate_};
    controller_ = std::make_unique<AdaptiveQualityController>(
        cfg, baseline, [this](int level, const VideoParams& p) {
          std::shared_ptr<rtc::DataChannel> dc;
          {
            std::lock_guard<std::mutex> lock(mu_);
            pending_params_ = p;
            pending_reconfig_ = true;
            auto it = viewers_.find(primary_id_);
            if (it != viewers_.end()) dc = it->second->dc;
          }
          if (dc && dc->isOpen()) {
            try {
              dc->send(json{{"type", "quality_level"}, {"level", level},
                            {"params", {{"width", p.width},
                                        {"height", p.height},
                                        {"fps", p.fps},
                                        {"bitrate_bps", p.bitrate_bps}}}}
                           .dump());
            } catch (...) {}
          }
        });
    running_ = true;
    controller_thread_ = std::thread([this] { controllerLoop(); });
  } else {
    running_ = true;
  }

  std::printf("publisher: encoder=%s %dx%d@%d %dkbps ws=%d http=%d web=%s\n",
              enc_kind_.c_str(), cur_width_, cur_height_, cur_fps_,
              cur_bitrate_ / 1000, opt_.ws_port, opt_.http_port,
              opt_.web_root.c_str());
  std::fflush(stdout);
  return true;
}

bool Publisher::openEncoder() {
  std::string err;
  pipeline_start_us_ = now_us();
  if (enc_kind_ == "x264") {
    X264EncoderConfig c;
    c.width = cur_width_;
    c.height = cur_height_;
    c.fps = cur_fps_;
    c.bitrate_bps = cur_bitrate_;
    c.gop = cur_fps_;
    if (!x264_.open(c, &err)) {
      std::fprintf(stderr, "x264 open failed: %s\n", err.c_str());
      return false;
    }
  } else {
    MppEncoderConfig c;
    c.width = cur_width_;
    c.height = cur_height_;
    c.fps = cur_fps_;
    c.bitrate_bps = cur_bitrate_;
    c.gop = opt_.gop > 0 ? opt_.gop : cur_fps_;
    c.low_delay_split = opt_.low_delay_split;
    if (!mpp_.open(c, &err)) {
      std::fprintf(stderr, "MPP open failed: %s\n", err.c_str());
      return false;
    }
  }
  enc_open_ = true;
  return true;
}

void Publisher::onWsClient(std::shared_ptr<rtc::WebSocket> ws) {
  auto viewer = std::make_shared<Viewer>();
  viewer->join_ms = mono_ms();
  viewer->ws = ws;
  std::weak_ptr<Viewer> weak_viewer = viewer;

  // Keep the Viewer alive through the signaling socket's lifetime: before
  // "hello" it is not yet in viewers_, so weak captures would die immediately.
  ws->onMessage([this, viewer](rtc::message_variant data) {
    if (auto s = std::get_if<std::string>(&data)) {
      onSignalMessage(viewer, *s);
    }
  });
  ws->onClosed([this, viewer]() {
    auto v = viewer;
    bool accepted = false;
    std::shared_ptr<rtc::WebSocket> old_ws;
    std::shared_ptr<rtc::PeerConnection> old_pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      accepted = v->accepted;
      old_ws = std::move(v->ws);  // break the ws -> callback -> viewer -> ws cycle
      auto it = viewers_.find(v->id);
      if (it != viewers_.end() && it->second == v) {
        viewers_.erase(it);
        if (primary_id_ == v->id) primary_id_.clear();
        v->removed_ms = mono_ms();
        v->remove_reason = "ws_closed";
        archived_.push_back(v);
      }
      old_pc = v->pc;
    }
    if (!accepted) return;
    if (old_pc) {
      try { old_pc->close(); } catch (...) {}
    }
  });
}

void Publisher::onSignalMessage(std::shared_ptr<Viewer> viewer,
                                const std::string& text) {
  json msg;
  try {
    msg = json::parse(text);
  } catch (...) {
    return;
  }
  const std::string type = msg.value("type", "");
  auto send_to = [&](const json& j) {
    std::shared_ptr<rtc::WebSocket> ws;
    {
      std::lock_guard<std::mutex> lock(mu_);
      ws = viewer->ws;
    }
    if (ws && ws->isOpen()) ws->send(j.dump());
  };

  if (type == "hello") {
    std::string id = msg.value("id", "");
    std::string role = msg.value("role", "auto");
    bool accepted = false;
    bool already_accepted = false;
    std::string reason;
    std::string assigned_role;
    std::shared_ptr<rtc::PeerConnection> replaced_pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (viewer->accepted) {
        already_accepted = true;
        assigned_role = viewer->role;
      } else {
        // Reconnect with the same id replaces the old slot (keeps viewer count).
        if (!id.empty()) {
          auto it = viewers_.find(id);
          if (it != viewers_.end() && it->second != viewer) {
            auto old = it->second;
            viewers_.erase(it);
            old->removed_ms = mono_ms();
            old->remove_reason = "replaced";
            archived_.push_back(old);
            replaced_pc = old->pc;
          }
        }
        if (static_cast<int>(viewers_.size()) >= opt_.max_viewers) {
          reason = "busy";
        } else {
          if (id.empty()) id = "v" + std::to_string(++next_viewer_num_);
          viewer->id = id;
          viewer->accepted = true;
          if (role == "primary") {
            if (!primary_id_.empty() && primary_id_ != id) {
              auto old = viewers_.find(primary_id_);
              if (old != viewers_.end()) old->second->role = "secondary";
            }
            primary_id_ = id;
            viewer->role = "primary";
          } else if (primary_id_.empty()) {
            primary_id_ = id;
            viewer->role = "primary";
          } else {
            viewer->role = "secondary";
          }
          assigned_role = viewer->role;
          viewers_[id] = viewer;
          accepted = true;
        }
      }
    }
    if (replaced_pc) {
      try { replaced_pc->close(); } catch (...) {}
    }
    if (already_accepted) {
      send_to(json{{"type", "hello_ack"}, {"accepted", true},
                   {"id", viewer->id}, {"role", assigned_role},
                   {"max_viewers", opt_.max_viewers}});
      return;
    }
    if (accepted) {
      send_to(json{{"type", "hello_ack"}, {"accepted", true},
                   {"id", viewer->id}, {"role", assigned_role},
                   {"max_viewers", opt_.max_viewers}});
    } else {
      send_to(json{{"type", "hello_ack"}, {"accepted", false},
                   {"reason", reason},
                   {"max_viewers", opt_.max_viewers}});
      // Let the message flush, then close the rejected socket.
      std::shared_ptr<rtc::WebSocket> ws;
      {
        std::lock_guard<std::mutex> lock(mu_);
        ws = viewer->ws;
      }
      std::thread([ws]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (ws) {
          try { ws->close(); } catch (...) {}
        }
      }).detach();
    }
    return;
  }

  if (!viewer->accepted) return;

  if (type == "offer" || type == "answer") {
    const std::string sdp = msg.value("description", "");
    if (type != "offer" || sdp.empty()) return;
    std::shared_ptr<rtc::PeerConnection> old_pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (viewer->pc) {
        viewer->reconnects++;
        old_pc = viewer->pc;
        viewer->pc.reset();
        viewer->track.reset();
        viewer->dc.reset();
        viewer->connected = false;
      }
    }
    if (old_pc) {
      try { old_pc->close(); } catch (...) {}
    }
    try {
      createPeerConnection(viewer, sdp);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "createPeerConnection failed: %s\n", e.what());
      send_to(json{{"type", "error"}, {"id", viewer->id}, {"message", e.what()}});
    }
    return;
  }

  if (type == "candidate") {
    const std::string cand = msg.value("candidate", "");
    const std::string mid = msg.value("mid", "");
    std::string key;
    if (!parseUsableRemoteCandidate(cand, &key)) return;
    std::shared_ptr<rtc::PeerConnection> pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!viewer->pc) return;
      if (viewer->remote_candidate_keys.size() >=
          static_cast<size_t>(kMaxRemoteCandidatesPerPeer))
        return;
      if (!viewer->remote_candidate_keys.insert(key).second) return;
      pc = viewer->pc;
    }
    try {
      pc->addRemoteCandidate(rtc::Candidate(cand, mid));
    } catch (const std::exception& e) {
      std::fprintf(stderr, "addRemoteCandidate failed: %s\n", e.what());
    }
    return;
  }

  if (type == "ice_restart") {
    const std::string sdp = msg.value("description", "");
    json result = {{"type", "ice_restart_result"}, {"id", viewer->id}};
    std::shared_ptr<rtc::PeerConnection> pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      pc = viewer->pc;
    }
    bool ok = false;
    std::string error;
    if (!pc || sdp.empty()) {
      error = "no active peer connection or empty offer";
    } else {
      try {
        pc->setRemoteDescription(rtc::Description(sdp, "offer"));
        ok = true;
      } catch (const std::exception& e) {
        error = e.what();
      }
    }
    result["ok"] = ok;
    result["error"] = error;
    result["libdatachannel"] = "0.24.1";
    {
      std::lock_guard<std::mutex> lock(mu_);
      ice_restart_attempts_.push_back(
          {{"viewer", viewer->id}, {"ok", ok}, {"error", error},
           {"ts_ms", mono_ms()}});
    }
    send_to(result);
    return;
  }

  if (type == "media_config") {
    VideoParams defaults;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (viewer->role != "primary") return;
      defaults = {cur_width_, cur_height_, cur_fps_, cur_bitrate_};
    }
    VideoParams p = parseVideoParams(msg, defaults);
    if (controller_) controller_->onManualConfig(p, mono_ms());
    return;
  }

  if (type == "bye") {
    removeViewer(viewer->id, "bye", true);
    return;
  }
}

void Publisher::createPeerConnection(std::shared_ptr<Viewer> viewer,
                                     const std::string& offer_sdp) {
  const std::string video_mid = findVideoMid(offer_sdp);
  if (video_mid.empty()) throw std::runtime_error("no video m-line in offer");
  const int pt = pickH264PayloadType(offer_sdp);
  if (pt < 0) throw std::runtime_error("no H.264 payload type in offer");

  rtc::Configuration pc_config;
  pc_config.enableIceTcp = false;
  auto pc = std::make_shared<rtc::PeerConnection>(pc_config);

  int ssrc = 0;
  {
    std::lock_guard<std::mutex> lock(mu_);
    ssrc = next_ssrc_++;
  }
  const std::string cname = "robot_" + std::to_string(ssrc);
  const std::string msid = "stream_" + viewer->id;

  rtc::Description::Video media(video_mid, rtc::Description::Direction::SendOnly);
  media.addH264Codec(pt, "profile-level-id=42e01f;packetization-mode=1;"
                         "level-asymmetry-allowed=1");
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
    if (v->pc != pc) return;
    v->pli_count++;
    v->pli_ms = mono_ms();
    pli_received_++;
    need_idr_ = true;
  }));
  track->setMediaHandler(packetizer);

  pc->onLocalDescription([this, weak_viewer, pc](rtc::Description d) {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::shared_ptr<rtc::WebSocket> ws;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (v->pc != pc) return;
      ws = v->ws;
    }
    if (ws && ws->isOpen())
      ws->send(json{{"type", d.typeString()}, {"id", v->id},
                    {"description", std::string(d)}}.dump());
  });
  pc->onLocalCandidate([this, weak_viewer, pc](rtc::Candidate c) {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::shared_ptr<rtc::WebSocket> ws;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (v->pc != pc) return;
      ws = v->ws;
    }
    if (ws && ws->isOpen())
      ws->send(json{{"type", "candidate"}, {"id", v->id},
                    {"candidate", std::string(c)}, {"mid", c.mid()}}.dump());
  });
  pc->onStateChange([this, weak_viewer, pc](rtc::PeerConnection::State state) {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (v->pc == pc && state != rtc::PeerConnection::State::Connected)
      v->connected = false;
  });

  track->onOpen([this, weak_viewer, pc]() {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (v->pc != pc) return;
    v->connected = true;
    v->track_open_ms = mono_ms();
    v->waiting_first_au = true;
    need_idr_ = true;
    new_viewer_idr_++;
  });
  track->onClosed([this, weak_viewer, pc]() {
    auto v = weak_viewer.lock();
    if (!v) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (v->pc == pc) v->connected = false;
  });

  pc->onDataChannel([this, weak_viewer, pc](std::shared_ptr<rtc::DataChannel> dc) {
    auto v = weak_viewer.lock();
    if (!v) return;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (v->pc != pc) return;
      v->dc = dc;
    }
    dc->onOpen([this, weak_viewer, dc]() {
      auto v = weak_viewer.lock();
      if (!v) return;
      const int level = controller_ ? controller_->currentLevel() : 0;
      std::string msg;
      {
        std::lock_guard<std::mutex> lock(mu_);
        if (v->dc != dc) return;
        msg = json{{"type", "quality_state"}, {"level", level},
                   {"width", cur_width_}, {"height", cur_height_},
                   {"fps", cur_fps_}, {"bitrate_bps", cur_bitrate_}}.dump();
      }
      try { dc->send(msg); } catch (...) {}
    });
    dc->onMessage([this, weak_viewer, dc](rtc::message_variant data) {
      if (auto s = std::get_if<std::string>(&data)) {
        auto v = weak_viewer.lock();
        if (!v) return;
        {
          std::lock_guard<std::mutex> lock(mu_);
          if (v->dc != dc) return;
        }
        handleControl(v, *s);
      }
    });
    dc->onClosed([this, weak_viewer, dc]() {
      auto v = weak_viewer.lock();
      if (!v) return;
      std::lock_guard<std::mutex> lock(mu_);
      if (v->dc == dc) v->dc.reset();
    });
  });

  {
    std::lock_guard<std::mutex> lock(mu_);
    viewer->pc = pc;
    viewer->track = track;
    viewer->connected = false;
    viewer->remote_candidate_keys.clear();
  }
  pc->setRemoteDescription(rtc::Description(offer_sdp, "offer"));
}

void Publisher::handleControl(std::shared_ptr<Viewer> viewer,
                              const std::string& text) {
  json msg;
  try {
    msg = json::parse(text);
  } catch (...) {
    return;
  }
  const std::string type = msg.value("type", "");
  if (type == "e2e_report") {
    E2eReport r = parseE2eReport(msg);
    bool primary = false;
    bool feed = false;
    {
      std::lock_guard<std::mutex> lock(mu_);
      primary = viewer->role == "primary";
      if (primary) {
        r.frame_drop_delta =
            viewer->has_last_dropped &&
                    r.frames_dropped >= viewer->last_frames_dropped
                ? r.frames_dropped - viewer->last_frames_dropped
                : 0;
        viewer->last_frames_dropped = r.frames_dropped;
        viewer->has_last_dropped = true;
        r.report_count = ++viewer->reports_received;
        feed = controller_ != nullptr && opt_.adaptive;
      } else {
        viewer->reports_received++;
      }
      viewer->has_last_report = true;
      viewer->last_report = msg;
    }
    if (feed) controller_->onReport(r, mono_ms());
    return;
  }
  if (type == "media_config") {
    bool primary = false;
    VideoParams defaults;
    {
      std::lock_guard<std::mutex> lock(mu_);
      primary = viewer->role == "primary";
      defaults = {cur_width_, cur_height_, cur_fps_, cur_bitrate_};
    }
    if (!primary) return;
    VideoParams p = parseVideoParams(msg, defaults);
    if (controller_) controller_->onManualConfig(p, mono_ms());
    return;
  }
}

void Publisher::removeViewer(const std::string& id, const std::string& reason,
                             bool close_ws) {
  std::shared_ptr<Viewer> v;
  std::shared_ptr<rtc::PeerConnection> pc;
  std::shared_ptr<rtc::WebSocket> ws;
  {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = viewers_.find(id);
    if (it == viewers_.end()) return;
    v = it->second;
    viewers_.erase(it);
    if (primary_id_ == id) primary_id_.clear();
    v->removed_ms = mono_ms();
    v->remove_reason = reason;
    archived_.push_back(v);
    pc = v->pc;
    ws = v->ws;
  }
  if (pc) {
    try { pc->close(); } catch (...) {}
  }
  if (close_ws && ws) {
    try { ws->close(); } catch (...) {}
  }
}

void Publisher::controllerLoop() {
  int64_t last_tick = mono_ms();
  while (running_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const int64_t now = mono_ms();
    if (now - last_tick >= 200) {
      last_tick = now;
      if (controller_) controller_->tick(now);
    }
  }
}

void Publisher::applyPendingReconfig() {
  VideoParams p;
  bool apply = false;
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (pending_reconfig_) {
      p = pending_params_;
      pending_reconfig_ = false;
      apply = true;
    }
  }
  if (!apply) return;
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (p.width == cur_width_ && p.height == cur_height_ && p.fps == cur_fps_ &&
        p.bitrate_bps == cur_bitrate_)
      return;
  }
  if (enc_kind_ == "mpp") {
    MppEncoderConfig c;
    c.width = p.width;
    c.height = p.height;
    c.fps = p.fps;
    c.bitrate_bps = p.bitrate_bps;
    c.gop = p.fps;
    c.low_delay_split = opt_.low_delay_split;
    std::string err;
    if (!mpp_.reconfigure(c, &err)) {
      std::fprintf(stderr, "MPP reconfigure failed: %s\n", err.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mu_);
      cur_width_ = p.width;
      cur_height_ = p.height;
      cur_fps_ = p.fps;
      cur_bitrate_ = p.bitrate_bps;
      last_reconfig_ms_ = mono_ms();
      reconfig_idr_++;
      need_idr_ = true;
    }
  } else {
    // Software fallback keeps its fixed profile; only record the request.
    std::fprintf(stderr, "x264 fallback: adaptive reconfig ignored (%dx%d@%d)\n",
                 p.width, p.height, p.fps);
  }
}

void Publisher::broadcastAu(const EncodedAccessUnit& au) {
  const uint32_t rtp_ts =
      static_cast<uint32_t>((static_cast<uint64_t>(au.pts_us) * 90000ULL) / 1000000ULL);
  std::vector<std::shared_ptr<Viewer>> targets;
  {
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& kv : viewers_) targets.push_back(kv.second);
  }
  const int64_t now = mono_ms();
  for (auto& v : targets) {
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::PeerConnection> pc;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (viewers_.find(v->id) == viewers_.end() || viewers_.find(v->id)->second != v) continue;
      if (v->waiting_first_au) {
        if (!au.key) continue;
        v->waiting_first_au = false;
        v->first_au_key = true;
        v->first_au_ms = now;
      }
      track = v->track;
      pc = v->pc;
    }
    if (!track || !track->isOpen()) continue;
    size_t buffered = 0;
    try { buffered = track->bufferedAmount(); } catch (...) {}
    if (buffered > static_cast<size_t>(opt_.max_queue_bytes) && !au.key) {
      std::lock_guard<std::mutex> lock(mu_);
      v->dropped_frames++;
      need_idr_ = true;
      continue;
    }
    bool ok = true;
    try {
      track->sendFrame(reinterpret_cast<const std::byte*>(au.data.data()),
                       au.data.size(), rtc::FrameInfo(rtp_ts));
    } catch (const std::exception& e) {
      ok = false;
      std::fprintf(stderr, "sendFrame failed for %s: %s\n", v->id.c_str(), e.what());
    }
    if (!ok) continue;
    std::lock_guard<std::mutex> lock(mu_);
    v->frames_sent++;
    if (au.key) v->keyframes_sent++;
    v->bytes_sent += au.data.size();
    if (buffered > v->max_buffered) v->max_buffered = buffered;
    send_queue_samples_++;
    send_queue_sum_ += buffered;
    if (buffered > send_queue_max_) send_queue_max_ = buffered;
    if (au.key) {
      if (v->pli_ms > 0 && v->last_key_au_ms < v->pli_ms)
        v->idr_after_pli_ms = now - v->pli_ms;
      v->last_key_au_ms = now;
    }
    (void)pc;
  }
}

void Publisher::drainAndBroadcast() {
  if (enc_kind_ == "mpp") {
    std::vector<uint8_t> au;
    int64_t au_pts = 0;
    bool au_has_idr = false;
    while (mpp_.pollPacket(
        &au, &au_pts, &au_has_idr,
        [this](const std::vector<uint8_t>& data, int64_t pts, bool idr) {
          EncodedAccessUnit a;
          a.data = data;
          a.pts_us = pts;
          a.key = idr;
          if (!encode_latencies_us_.empty())
            a.encode_us = static_cast<int64_t>(encode_latencies_us_.back());
          pending_aus_.push_back(std::move(a));
        },
        &encode_latencies_us_, nullptr, nullptr)) {
    }
  } else {
    EncodedAccessUnit a;
    while (x264_.takeAccessUnit(&a)) {
      encode_latencies_us_.push_back(static_cast<double>(a.encode_us));
      pending_aus_.push_back(std::move(a));
    }
  }
  while (!pending_aus_.empty()) {
    EncodedAccessUnit a = std::move(pending_aus_.front());
    pending_aus_.pop_front();
    ++aus_encoded_;
    bytes_encoded_ += a.data.size();
    if (a.key) ++key_aus_;
    if (first_packet_us_ < 0) first_packet_us_ = now_us() - pipeline_start_us_;
    if (a.key && first_idr_us_ < 0) first_idr_us_ = now_us() - pipeline_start_us_;
    last_au_pts_us_ = a.pts_us;
    broadcastAu(a);
  }
}

void Publisher::run() {
  const int64_t start_us = now_us();
  int64_t next_frame_us = start_us;
  int64_t frame_index = 0;
  const int64_t end_us =
      opt_.seconds > 0 ? start_us + static_cast<int64_t>(opt_.seconds * 1e6) : 0;

  while (!stop_requested_ && !(end_us > 0 && now_us() >= end_us)) {
    applyPendingReconfig();
    const int64_t now = now_us();
    if (now < next_frame_us) {
      std::this_thread::sleep_for(std::chrono::microseconds(
          std::min<int64_t>(next_frame_us - now, 2000)));
      continue;
    }
    const int64_t pts_us = now - pipeline_start_us_;
    bool want_idr = false;
    int fps = 30;
    {
      std::lock_guard<std::mutex> lock(mu_);
      want_idr = need_idr_;
      need_idr_ = false;
      fps = cur_fps_;
    }
    const int gop = fps > 0 ? fps : 30;
    if (frame_index > 0 && frame_index % gop == 0) {
      want_idr = true;
      gop_idr_++;
    }
    if (want_idr) {
      idr_requests_++;
      if (enc_kind_ == "mpp") mpp_.requestIdr();
      else x264_.requestIdr();
    }
    if (enc_kind_ == "mpp") {
      if (!mpp_.putFrame(pts_us)) {
        dropped_puts_++;
        drainAndBroadcast();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
    } else {
      x264_.putFrame(frame_index, pts_us);
    }
    ++frame_index;
    {
      std::lock_guard<std::mutex> lock(mu_);
      ++frames_encoded_;
    }
    drainAndBroadcast();
    next_frame_us += 1000000LL / std::max(1, fps);
    if (next_frame_us < now_us() - 200000) next_frame_us = now_us() + 1000000LL / std::max(1, fps);
  }
  // Drain remaining packets.
  for (int i = 0; i < 50; ++i) {
    drainAndBroadcast();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  stopped_ms_ = mono_ms();
  running_ = false;  // lets main()'s watcher thread finish after --seconds
}

json Publisher::statusJson() {
  // Read the controller before taking mu_: the controller's apply callback
  // runs under the controller lock and then takes mu_, so taking the
  // controller lock while holding mu_ would invert the lock order.
  const int quality_level = controller_ ? controller_->currentLevel() : 0;
  VideoParams quality_params;
  if (controller_) quality_params = controller_->currentParams();
  std::lock_guard<std::mutex> lock(mu_);
  json j;
  j["encoder"] = enc_kind_;
  j["width"] = cur_width_;
  j["height"] = cur_height_;
  j["fps"] = cur_fps_;
  j["bitrate_bps"] = cur_bitrate_;
  j["viewers"] = viewers_.size();
  j["max_viewers"] = opt_.max_viewers;
  j["frames_encoded"] = frames_encoded_;
  j["aus_encoded"] = aus_encoded_;
  j["key_aus"] = key_aus_;
  j["bytes_encoded"] = bytes_encoded_;
  j["pli_received"] = pli_received_;
  j["new_viewer_idr"] = new_viewer_idr_;
  j["idr_requests"] = idr_requests_;
  j["quality_level"] = quality_level;
  if (controller_) {
    const auto& p = quality_params;
    j["quality_params"] = {{"width", p.width}, {"height", p.height},
                           {"fps", p.fps}, {"bitrate_bps", p.bitrate_bps}};
  }
  json vs = json::array();
  for (auto& kv : viewers_) {
    const auto& v = kv.second;
    vs.push_back({{"id", v->id}, {"role", v->role}, {"connected", v->connected},
                  {"frames_sent", v->frames_sent}, {"keyframes_sent", v->keyframes_sent},
                  {"bytes_sent", v->bytes_sent}, {"pli_count", v->pli_count},
                  {"first_au_key", v->first_au_key},
                  {"join_to_first_au_ms", v->first_au_ms >= 0 ? v->first_au_ms - v->join_ms : -1},
                  {"max_buffered", v->max_buffered},
                  {"reports_received", v->reports_received}});
  }
  j["viewer_list"] = vs;
  return j;
}

void Publisher::writeSummary() {
  json j;
  const int quality_level = controller_ ? controller_->currentLevel() : 0;
  std::vector<AdaptiveQualityController::Event> quality_events;
  if (controller_) quality_events = controller_->events();
  std::lock_guard<std::mutex> lock(mu_);
  const double duration_s = (stopped_ms_ > started_ms_ ? stopped_ms_ - started_ms_ : 0) / 1000.0;
  j["encoder"] = enc_kind_;
  j["duration_s"] = duration_s;
  j["baseline"] = {{"width", opt_.width}, {"height", opt_.height},
                   {"fps", opt_.fps}, {"bitrate_bps", opt_.bitrate_bps},
                   {"gop", opt_.gop}};
  j["final_params"] = {{"width", cur_width_}, {"height", cur_height_},
                       {"fps", cur_fps_}, {"bitrate_bps", cur_bitrate_}};
  j["frames_encoded"] = frames_encoded_;
  j["aus_encoded"] = aus_encoded_;
  j["key_aus"] = key_aus_;
  j["bytes_encoded"] = bytes_encoded_;
  j["fps_actual"] = duration_s > 0 ? frames_encoded_ / duration_s : 0;
  j["kbps_actual"] = duration_s > 0 ? bytes_encoded_ * 8.0 / duration_s / 1000.0 : 0;
  j["encode_latency_us"] = {{"p50", percentile(encode_latencies_us_, 0.50)},
                            {"p95", percentile(encode_latencies_us_, 0.95)},
                            {"max", percentile(encode_latencies_us_, 1.0)}};
  j["first_packet_us"] = first_packet_us_;
  j["first_idr_us"] = first_idr_us_;
  j["dropped_puts"] = dropped_puts_;
  j["send_queue"] = {{"samples", send_queue_samples_},
                     {"max_bytes", send_queue_max_},
                     {"avg_bytes", send_queue_samples_ ? send_queue_sum_ / send_queue_samples_ : 0}};
  j["pli_received"] = pli_received_;
  j["idr"] = {{"requests", idr_requests_}, {"on_new_viewer", new_viewer_idr_},
              {"on_reconfig", reconfig_idr_}, {"on_gop", gop_idr_}};
  j["ice_restart_attempts"] = ice_restart_attempts_;
  if (controller_) {
    j["quality_level"] = quality_level;
    json evs = json::array();
    for (const auto& e : quality_events) {
      evs.push_back({{"ts_ms", e.ts_ms}, {"kind", e.kind}, {"from", e.from_level},
                     {"to", e.to_level}, {"bad_percent", e.bad_percent},
                     {"samples", e.window_samples},
                     {"width", e.params.width}, {"height", e.params.height},
                     {"fps", e.params.fps}, {"bitrate_bps", e.params.bitrate_bps}});
    }
    j["quality_events"] = evs;
  }
  json vs = json::array();
  auto add_viewer = [&](const std::shared_ptr<Viewer>& v) {
    vs.push_back({{"id", v->id}, {"role", v->role}, {"frames_sent", v->frames_sent},
                  {"keyframes_sent", v->keyframes_sent}, {"bytes_sent", v->bytes_sent},
                  {"first_au_key", v->first_au_key},
                  {"join_to_first_au_ms", v->first_au_ms >= 0 ? v->first_au_ms - v->join_ms : -1},
                  {"first_au_after_track_ms", (v->first_au_ms >= 0 && v->track_open_ms >= 0) ? v->first_au_ms - v->track_open_ms : -1},
                  {"pli_count", v->pli_count},
                  {"idr_after_pli_ms", v->idr_after_pli_ms},
                  {"max_buffered", v->max_buffered},
                  {"dropped_frames", v->dropped_frames},
                  {"reports_received", v->reports_received},
                  {"reconnects", v->reconnects},
                  {"last_report", v->has_last_report ? v->last_report : json(nullptr)},
                  {"removed_ms", v->removed_ms}, {"remove_reason", v->remove_reason}});
  };
  for (auto& kv : viewers_) add_viewer(kv.second);
  for (auto& v : archived_) add_viewer(v);
  j["viewers"] = vs;
  j["results"] = results_;
  if (!opt_.summary_json.empty()) {
    std::ofstream out(opt_.summary_json);
    out << j.dump(2);
  }
}

void Publisher::stop() {
  // requestStop() (SIGINT/SIGTERM) also sets stop_requested_, so this must be
  // idempotent rather than an early return: converging on one shutdown pass
  // keeps controller_thread_ joined and the MPP context closed on every path.
  const bool first = !stop_done_.exchange(true);
  stop_requested_ = true;
  running_ = false;
  if (first) {
    if (controller_thread_.joinable()) controller_thread_.join();
  }
  if (ws_server_) {
    try { ws_server_->stop(); } catch (...) {}
    ws_server_.reset();
  }
  if (http_server_) {
    http_server_->stop();
    http_server_.reset();
  }
  if (enc_open_) {
    if (enc_kind_ == "mpp") {
      // Drain frames that are still inside MPP before destroying the context;
      // otherwise their input frames/meta leak at shutdown.
      for (int i = 0; i < 1000 && mpp_.frames_out < mpp_.frames_in; ++i) {
        std::vector<uint8_t> au;
        int64_t pts = 0;
        bool idr = false;
        mpp_.pollPacket(
            &au, &pts, &idr,
            [](const std::vector<uint8_t>&, int64_t, bool) {}, nullptr,
            nullptr, nullptr);
        if (mpp_.frames_out >= mpp_.frames_in) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      mpp_.close();
    } else {
      x264_.close();
    }
    enc_open_ = false;
  }
  if (started_ms_ > 0 && stopped_ms_ <= 0) stopped_ms_ = mono_ms();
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
    else if (a == "--encoder") opt.encoder = next();
    else if (a == "--bind") opt.bind_address = next();
    else if (a == "--summary") opt.summary_json = next();
    else if (a == "--width") opt.width = std::atoi(next());
    else if (a == "--height") opt.height = std::atoi(next());
    else if (a == "--fps") opt.fps = std::atoi(next());
    else if (a == "--bitrate") opt.bitrate_bps = std::atoi(next());
    else if (a == "--gop") opt.gop = std::atoi(next());
    else if (a == "--max-viewers") opt.max_viewers = std::atoi(next());
    else if (a == "--seconds") opt.seconds = std::atof(next());
    else if (a == "--no-split") opt.low_delay_split = false;
    else if (a == "--no-adaptive") opt.adaptive = false;
    else if (a == "--max-queue-bytes") opt.max_queue_bytes = std::atoi(next());
  }

  // Keep libdatachannel quiet but log warnings/errors to stderr.
  rtc::InitLogger(rtc::LogLevel::Warning);

  Publisher pub(opt);
  if (!pub.start()) return 1;

  std::atomic<bool> signal_stop{false};
  // libdatachannel keeps running; run() returns when seconds elapses or the
  // signal handler sets stop_requested via Publisher::requestStop().
  std::signal(SIGINT, [](int) { g_stop.store(true); });
  std::signal(SIGTERM, [](int) { g_stop.store(true); });
  std::thread watcher([&] {
    while (!g_stop.load() && pub.running()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (g_stop.load()) pub.requestStop();
  });
  pub.run();
  watcher.join();
  pub.stop();
  pub.writeSummary();
  std::printf("publisher: stopped\n");
  return 0;
}
