# 票 16 浏览器验收与端到端控制时延实测

`console_acceptance.py` 是板端浏览器验收驱动（Python 3 + `websockets` + Chromium DevTools Protocol）：
它通过 CDP 驱动真实控制台页面的 admin/operator/viewer 三个 target，覆盖配对码生成、
一个 session 建立 AV/Data 两条 PeerConnection、视频/音频轨与 OSD、角色门控、接管/释放/恢复/
E-stop/PTT/扬声器静音、失焦/隐藏 deadman→SAFE_STOP 呈现、admin 强制释放、viewer 服务端拒绝、
admin 踢出会话，以及无浏览器控制台报错；并从 `/robot_webrtc/control_state` 读取控制面 p95 时延。

## 运行（板端 + VM）

0. VMware 仓库根目录执行 `bash tools/sync_code_to_board.sh --sync-only` 把 `web/` 与 `tools/webrtc/`
   （含本驱动和共享 CDP 辅助 `tools/webrtc/common/cdp_console.py`）同步到板端 `/home/cat/work/robot-webrtc/`；
   板端命令从该工作区运行，不再手工逐文件拷贝。
1. VM 启动信令（HTTP 给设备用 `ws://192.168.188.5:18000/ws`；浏览器经同 hub 的 Caddy HTTPS
   `https://192.168.188.5:18443` 加载，`SIGNALING_ALLOWED_ORIGINS` 含该 HTTPS origin）：
   ```bash
   docker run -d --name t16-signaling -p 18000:8000 \
     -v <repo>/web:/srv/web:ro --env-file /tmp/t16-signaling.env \
     robot-webrtc-vps-signaling:latest
   docker run -d --name t16-caddy --network host \
     -v /tmp/t16-Caddyfile:/etc/caddy/Caddyfile:ro \
     -v /tmp/t16-certs:/certs:ro caddy:2.8.4 \
     caddy run --config /etc/caddy/Caddyfile --adapter caddyfile
   ```
   设备节点参数 `signaling_url:=ws://192.168.188.5:18000/ws`，`streaming:=true`；
   Data 节点另设 `nav2_actions_enabled:=false`（无 Nav2 的台架接管跳过取消闸门）、
   `jwt_secret` 与信令 `SIGNALING_JWT_SECRET` 一致、`robot_id:=robot`。
   板端发布假 `/odom`（零速）供接管停稳闸门使用。
2. 板端启动 AV 节点（`capture_enabled:=false encode_enabled:=false audio_enabled:=true`，
   本机无相机/编码器时验证轨道与音频/控制协议）与 Data 节点；启动 headless Chromium（9222）和
   `/robot_webrtc/control_state` 订阅脚本（`/tmp/t16_capture_control_state.py` →
   `/tmp/t16_control_state.log`）。
3. 用 admin 引导码运行：
   ```bash
   python3 console_acceptance.py --cdp=http://127.0.0.1:9222 \
     --base=https://192.168.188.5:18443 --admin_code=<引导码> \
     --hold_ms=12000 --out=/tmp/t16-console-acceptance.json
   ```
   需要 `--ignore-certificate-errors`（自签 Caddy 证书）与 `--use-fake-ui-for-media-stream
   --use-fake-device-for-media-stream`（headless 假麦克风）启动 Chromium。

## 2026-12-26 板端实测结果

证据：[`results/console_acceptance_board.json`](results/console_acceptance_board.json)。

- 环境：Embedfire LubanCat-5（RK3588，8 核），Ubuntu 24.04.5，内核 6.1.172，
  Chromium 151.0.7922.169 headless；浏览器与 AV/Data 节点同机（host candidates），
  信令经 VM LAN；motion 发送 20 Hz；`nav2_actions_enabled=false` + 零速假 `/odom`。
- 控制时延（读 `/robot_webrtc/control_state`，`last_transition_reason=deadman_released` 快照；
  `measurements.control_latency` 字段）：`control_latency_ms_p95 = 16.7806 ms`（≤50 ms），
  `arbiter_latency_ms_p95 = 0.1934 ms`（≤20 ms），`last_reject_reason = ""`。
  样本：浏览器在 REMOTE 期间发送并被接受的 motion 帧共 **270 帧**（12 s 按键段 246 帧 + 松键后的零速保持帧；
  帧率 20.5 Hz；另有 1 帧 deadman=false 停止帧进入节点统计）；节点 `LatencyStats` 环形窗口上限 512，
  只在 `handle_motion_frame()` 接受浏览器帧时喂样（`last_reject_reason` 为空说明窗口内无被拒帧），
  Nav2 命令不进入该窗口；`telemetry-state.vehicle.control_latency_p95_ms` 交叉验证为 16.7806 ms。
- 验收步骤全部通过且 `console_errors_total = 0`：operator 接管后 20 Hz 运动、松键零速保持 REMOTE、
  失焦与页面隐藏均立即 deadman=false 进 SAFE_STOP（横幅/状态/恢复按钮正确）、恢复 AUTO、释放、
  PTT/扬声器静音 ack、admin 接管并强制释放进 SAFE_STOP、viewer 只读 UI（无接管/PTT/admin 入口）
  且服务端对 viewer 的 takeover/estop 原始请求回 `forbidden`、admin 踢出 viewer、operator E-stop
  锁存呈现正确。
- 媒体：同一 session 建立 AV/Data 两条 PC；`control`/`motion`/`telemetry-state`/`telemetry-map` 与
  `av-control` 打开；视频/音频 track 各 1 条并挂到 `<video>`/`<audio>`；收到 100 个 Opus RTP 包，
  OSD Canvas 有绘制内容。

## 边界（如实记录）

- 板端无相机（`/dev/video11` 不存在）且本次 `encode_enabled=false`，视频轨协商/`ontrack`/元素挂载已验证，
  但未产生真实 H.264 视频帧解码；真实视频播放沿用票 04 的 Chromium 151 H.264 播放证据，
  AV 节点真实相机→EIS→MPP→WebRTC 整链受设备缺失限制（同票 09/12 边界）。
- 板端扬声器损坏且 headless Chromium 无音频输出 sink，可听播放仍受该环境限制；音频轨 RTP 接收、
  PTT/音量/静音 ack 与 AV 节点音频状态已通过真实协议验证（可听播放归修复后的音频硬件）。
- E-stop 锁存后需本地/网关解除再 rearm；本次只验证浏览器 E-stop 锁存与呈现，解除走既有本地路径，
  未在台架伪造网关解除。
- `control_state` 仅在状态描述变化时发布；本次在 REMOTE→SAFE_STOP（deadman_released）快照读到 p95，
  实时遥测字段 `telemetry-state.vehicle.control_latency_p95_ms` 交叉验证为 16.7806 ms。
- 浏览器与节点同机，控制时延不含 Wi-Fi/WAN 段；远端网络下的控制时延需在真实部署链路复测。
