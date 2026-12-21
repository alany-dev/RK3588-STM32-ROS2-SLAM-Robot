// libdatachannel 0.24.1 test receiver for the ticket-04 WebRTC benchmark.
//
// Connects to webrtc_publisher over WebSocket signaling, offers a recvonly
// H.264 video track, counts received access units and IDRs, and can send an
// explicit RTCP PLI (track->requestKeyframe()) on a schedule. Used to prove
// PLI -> IDR independently of the browser (Chrome has no JS API to request a
// keyframe on a receive-only track).
//
// Usage: webrtc_receiver --ws ws://127.0.0.1:8080 --id r1 --seconds 20
//        [--pli-at 5] [--pli-every 3] [--json out.json] [--verbose]
#include <rtc/rtc.hpp>

#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using json = nlohmann::json;
using namespace std::chrono_literals;

namespace {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

bool hasIdrNal(const rtc::binary& data) {
  for (size_t i = 0; i + 4 < data.size(); ++i) {
    const uint8_t* b = reinterpret_cast<const uint8_t*>(data.data()) + i;
    if (b[0] == 0 && b[1] == 0 && b[2] == 1) {
      if ((b[3] & 0x1f) == 5) return true;
      i += 2;
    } else if (b[0] == 0 && b[1] == 0 && b[2] == 0 && b[3] == 1) {
      if (i + 4 < data.size() && (b[4] & 0x1f) == 5) return true;
      i += 3;
    }
  }
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  std::string ws_url = "ws://127.0.0.1:8080";
  std::string id = "r1";
  std::string json_path;
  double seconds = 20.0;
  double pli_at = -1.0;
  double pli_every = 0.0;
  bool verbose = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--ws") ws_url = next();
    else if (a == "--id") id = next();
    else if (a == "--seconds") seconds = std::atof(next());
    else if (a == "--pli-at") pli_at = std::atof(next());
    else if (a == "--pli-every") pli_every = std::atof(next());
    else if (a == "--json") json_path = next();
    else if (a == "--verbose") verbose = true;
  }
  rtc::InitLogger(verbose ? rtc::LogLevel::Debug : rtc::LogLevel::Warning);

  auto ws = std::make_shared<rtc::WebSocket>();
  auto pc = std::make_shared<rtc::PeerConnection>();
  std::shared_ptr<rtc::Track> video_track;
  std::atomic<uint64_t> frames{0};
  std::atomic<uint64_t> idrs{0};
  std::atomic<uint64_t> plis_sent{0};
  std::atomic<int64_t> last_pli_ms{-1};
  std::atomic<int64_t> last_idr_after_pli_ms{-1};
  std::atomic<int64_t> first_frame_ms{-1};
  std::atomic<uint64_t> bytes{0};
  std::atomic<bool> accepted{false};
  std::atomic<bool> connected{false};
  std::mutex mu;
  const int64_t t0 = now_ms();

  // H.264 offer with constrained baseline, packetization-mode=1.
  rtc::Description::Video media("0", rtc::Description::Direction::RecvOnly);
  media.addH264Codec(96, "profile-level-id=42e01f;packetization-mode=1;"
                         "level-asymmetry-allowed=1");
  video_track = pc->addTrack(media);
  auto session = std::make_shared<rtc::RtcpReceivingSession>();
  auto depacketizer =
      std::make_shared<rtc::H264RtpDepacketizer>(rtc::NalUnit::Separator::StartSequence);
  // incomingChain runs tail-first, so the RtcpReceivingSession must be the
  // tail (raw RTP + RTCP first) and the depacketizer the head (RTP -> Annex-B
  // frame with FrameInfo) for onFrame to receive frames.
  depacketizer->addToChain(session);
  video_track->setMediaHandler(depacketizer);
  video_track->onFrame([&](rtc::binary data, rtc::FrameInfo info) {
    (void)info;
    const int64_t now = now_ms();
    if (first_frame_ms < 0) first_frame_ms = now - t0;
    frames++;
    bytes += data.size();
    if (hasIdrNal(data)) {
      idrs++;
      const int64_t pli = last_pli_ms.load();
      if (pli >= 0 && last_idr_after_pli_ms < 0 && now >= pli)
        last_idr_after_pli_ms = now - pli;
    }
  });

  pc->onLocalDescription([&](rtc::Description d) {
    if (ws->isOpen())
      ws->send(json{{"type", d.typeString()}, {"id", id},
                    {"description", std::string(d)}}.dump());
  });
  pc->onLocalCandidate([&](rtc::Candidate c) {
    if (ws->isOpen())
      ws->send(json{{"type", "candidate"}, {"id", id},
                    {"candidate", std::string(c)}, {"mid", c.mid()}}.dump());
  });
  pc->onStateChange([&](rtc::PeerConnection::State s) {
    if (s == rtc::PeerConnection::State::Connected) connected = true;
  });

  ws->onOpen([&]() {
    ws->send(json{{"type", "hello"}, {"id", id}, {"role", "secondary"}}.dump());
  });
  ws->onMessage([&](rtc::message_variant data) {
    if (!std::holds_alternative<std::string>(data)) return;
    json msg;
    try {
      msg = json::parse(std::get<std::string>(data));
    } catch (...) {
      return;
    }
    const std::string type = msg.value("type", "");
    if (type == "hello_ack") {
      if (!msg.value("accepted", false)) {
        std::fprintf(stderr, "rejected: %s\n", msg.value("reason", "").c_str());
        return;
      }
      accepted = true;
      pc->setLocalDescription();
    } else if (type == "answer") {
      try {
        pc->setRemoteDescription(
            rtc::Description(msg.value("description", ""), "answer"));
      } catch (const std::exception& e) {
        std::fprintf(stderr, "setRemoteDescription: %s\n", e.what());
      }
    } else if (type == "candidate") {
      try {
        pc->addRemoteCandidate(
            rtc::Candidate(msg.value("candidate", ""), msg.value("mid", "")));
      } catch (...) {}
    }
  });

  ws->open(ws_url);
  const int64_t start = now_ms();
  bool sent_pli_at = false;
  int64_t next_pli = pli_every > 0 ? start + static_cast<int64_t>(pli_every * 1000) : -1;
  while (now_ms() - start < static_cast<int64_t>(seconds * 1000)) {
    std::this_thread::sleep_for(50ms);
    const int64_t elapsed = now_ms() - start;
    if (pli_at >= 0 && !sent_pli_at && elapsed >= pli_at * 1000) {
      sent_pli_at = true;
      if (video_track->requestKeyframe()) {
        plis_sent++;
        last_pli_ms = now_ms();
        last_idr_after_pli_ms = -1;
      }
    }
    if (next_pli > 0 && now_ms() >= next_pli) {
      next_pli += static_cast<int64_t>(pli_every * 1000);
      if (video_track->requestKeyframe()) {
        plis_sent++;
        last_pli_ms = now_ms();
        last_idr_after_pli_ms = -1;
      }
    }
  }

  const double elapsed_s = (now_ms() - start) / 1000.0;
  const json out = {
      {"id", id},
      {"connected", connected.load()},
      {"frames", frames.load()},
      {"idrs", idrs.load()},
      {"bytes", bytes.load()},
      {"plis_sent", plis_sent.load()},
      {"last_pli_to_idr_ms", last_idr_after_pli_ms.load()},
      {"first_frame_ms", first_frame_ms.load()},
      {"fps_actual", frames.load() / elapsed_s},
      {"duration_s", elapsed_s},
  };
  std::printf("%s\n", out.dump().c_str());
  if (!json_path.empty()) {
    std::ofstream f(json_path);
    f << out.dump(2);
  }
  try { pc->close(); } catch (...) {}
  try { ws->close(); } catch (...) {}
  return 0;
}
