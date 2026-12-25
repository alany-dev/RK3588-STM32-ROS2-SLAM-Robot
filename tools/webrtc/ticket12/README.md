# 票 12 浏览器验收页

`av_audio_acceptance.html` 是只用于票 12 验收的零构建 ES module 页面：通过 VPS 信令以一次性 operator 配对码建立 AV PeerConnection（video recvonly + audio sendrecv）、打开 `av-control`，统计音视频 track、ping/pong 时钟偏移、e2e_report、media_stats、quality_level 与 audio_control ack，并在页面结束后把 JSON 结果 POST 到 `?result=` 指定的收集器。

页面依赖同目录的 `media-observation.js`（仓库 `web/media-observation.js`）和安全的 `audio_control`/`e2e_report` 协议。

本地验收步骤（板端/VM 均可，参考）：

1. 启动 `deploy/vps/signaling`（见 `deploy/vps/README.md`），准备允许的 origin 与 `SIGNALING_WEB_ROOT`（目录中包含本页与 `media-observation.js`）；
2. 以 admin 引导码取得 admin 会话并调用 `POST /api/admin/pairing-codes?token=...` 创建 `operator` 一次性码；
3. 启动 `robot_webrtc_av`（例如 `capture_enabled=false encode_enabled=false audio_enabled=true streaming=true signaling_url=ws://...`），确认 `/diagnostics` 的 `webrtc.signaling_state=ready`；
4. 用 Chromium 打开 `av_audio_acceptance.html?code=<operator码>&duration=15&result=http://<collector>/result`；无头 Chromium 在板端没有音频输出 sink 时只会验证到 RTP track 接收与协议，可听播放需要真实音频设备/控制台（票 16）。

证据：`tools/webrtc/results/ticket12_browser_board.json`（原始浏览器结果）、`ticket12_board.json`（汇总与边界）。
