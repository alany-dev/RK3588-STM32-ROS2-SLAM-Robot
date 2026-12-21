# MPP/软件编码与 WebRTC 基准

票 04（MPP/软件编码与 WebRTC 基准）的板端基准工具与结论。所有数字来自 LubanCat-5（RK3588，Linux 6.1.172，aarch64，Ubuntu 24.04.5，8 核：CPU0–3 A55 @1.8 GHz / CPU4–7 A76 @2.304 GHz）上的 `libdatachannel 0.24.1`、Rockchip MPP、FFmpeg 6.1.6（libx264）与 Chromium 151 headless；原始 JSON 在 `tools/webrtc/results/raw/webrtc_*.json`，汇总结论在 `tools/webrtc/results/benchmark_summary.json`。

## 结论速览（回填票 09 / 11 / 12 / 22）

| 项目 | 结论 |
|---|---|
| 视频编码 | MPP H.264 **Constrained Baseline**（profile 66 + constraint_set `(1<<16)\|3`）、level 40、无 B 帧、Annex-B；ffprobe `profile=Constrained Baseline, level=40, has_b_frames=0` |
| 默认档 L0 | **1536×864 @30 fps、4 Mbps CBR**（bps_min 15/16、bps_max 17/16），GOP 1 s（30 帧），`EACH_IDR` 随每个 IDR 重发 SPS/PPS，low-delay split `BY_BYTE` 8192；编码延迟 p50 33.4 ms / p95 44.8 ms（含排队与打包），实测 29.98 fps / 4141.7 kbps |
| 五档弱网表 | L0 1536×864@30 4.0 Mbps / L1 1280×720@21 2.8 Mbps / L2 1024×576@15 2.0 Mbps / L3 896×512@11 1.4 Mbps / L4 768×432@10 1.0 Mbps；重配→IDR 约 48.8–59.8 ms |
| 弱网控制 | 2 s 窗口、坏样本占比 ≥30% 降一档；连续 3 个好窗口且冷却 5 s 回升一档；7 s 无反馈收敛到 L2 且不深于 L2；手动配置重置 L0；`reportCount` 去重。9 组确定性单测全部通过 |
| 观众上限 | **4 观众**同时播放；第 5 个在创建 PeerConnection 前收到 `{"type":"hello_ack","accepted":false,"reason":"busy","max_viewers":4}`（`a_viewer5_rejected`：`rejected=true`、`playable=false`） |
| 新观众/PLI → IDR | 新观众首个 AU 为关键帧（join→first AU 158–236 ms）；接收端发 1 个 PLI 后发布端 `idr_after_pli_ms=82`、接收端 `last_pli_to_idr_ms=90`；浏览器无 requestKeyFrame API，PLI 用 `webrtc_receiver` 验证 |
| 观众断开隔离 | a4 在第 30 s 断开后 `/status` 从 `[a1,a2,a3,a4]` 变 `[a1,a2,a3]`，编码器帧计数继续，a6 新观众收到 IDR；4 场景日志均无泄漏、无 abort |
| 自适应实测 | 启动无反馈 7 s 先降到 L2（两条 samples=0 的 bad_window）；随后合成坏 e2e 报告驱动 L2→L3→L4；好网络阶段 L4→L3→L2→L1→L0；停止报告 >7 s 后回升到 L2 并封顶。最终 1024×576@15 2 Mbps，10 次重配 IDR；完整 L0→L4 路径由确定性单测覆盖 |
| 软件兜底 libx264 | 640×360@20 1.5 Mbps（实测 20.04 fps / 1507 kbps，编码 p50 8.7 ms，单核 CPU 41.3%）与 768×432@15 2 Mbps（15.04 fps / 2010 kbps，p50 12.4 ms，单核 CPU 46.0%），A55 绑定；Constrained Baseline level 31，无 B 帧 |
| 兜底首帧 | 独立基准启动→首包 35.8 ms / 35.6 ms；WebRTC 场景 D 首包 14.8 ms、浏览器首帧 0.143 s，远低于 5 s 预算 |
| ICE restart | **0.24.1 不支持**：libjuice `agent.c` 报 `ICE restart is not supported`，发布端返回 `Invalid ICE settings from remote SDP`；退化为完整 PeerConnection 重建 + 触发 IDR，实测恢复 1201 ms、视频继续播放（719 帧） |
| 发送队列 | `Track::bufferedAmount()` 每 AU 采样；A/B/C/D 全为 avg 0 / max 0 bytes、dropped_puts 0（板端本地连接无积压）；超 `--max-queue-bytes` 时只丢非关键帧并置 `need_idr_` 请求关键帧（本次修复，未在实测触发） |

## 目录

- `src/mpp_encoder.hpp` / `src/mpp_encoder_bench.cpp` — MPP 低延迟编码器封装与五档 sweep 基准；`src/nv12_pattern.hpp` 为编码器与基准共用的合成 NV12 纹理。
- `src/x264_encoder.hpp` / `src/x264_encoder_bench.cpp` — libx264 兜底编码器封装与基准。
- `src/quality_ladder.hpp` / `src/quality_ladder.cpp` / `quality_ladder_test.cpp` — 固定五档与自适应控制器，VM 可编译单测。
- `src/webrtc_publisher.cpp` — WebSocket 信令 + 静态 HTTP + 每观众 PeerConnection/视频 track/H.264 packetizer/SR/NACK/PLI + `av-control` DataChannel + 结果汇总 JSON。
- `src/webrtc_receiver.cpp` — libdatachannel 测试接收端，验证 PLI→IDR、NACK/SR 和 RTP 接收。
- `web/viewer.html` — 浏览器观众页：H.264 解码播放、`av-control` 建连、每秒 e2e 报告、质量事件记录、自动测试与结果回传 `/result`。
- `scripts/run_board_bench.sh` — 场景 A–D 自动化；`scripts/test_receiver_pli.sh` 接收端 PLI 验证。
- `results/raw/webrtc_*` — 全部原始结果；`results/benchmark_summary.json` — 机器可读汇总。

## 构建（板端）

依赖：`libdatachannel 0.24.1`（头 `/home/cat/local/include/rtc`，库 `/home/cat/local/lib`）、Rockchip MPP（`-lrockchip_mpp`）、FFmpeg 6.1.6 + libx264（`/home/cat/local`，系统 `/usr/bin/ffmpeg` 无 libx264）、nlohmann json、pthread。

```bash
cd src
export PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig
# publisher（MPP + x264）
g++ -std=c++17 -O2 -Wall -I/home/cat/local/include \
  -o /tmp/webrtc-build/webrtc_publisher webrtc_publisher.cpp quality_ladder.cpp \
  -L/home/cat/local/lib -Wl,-rpath,/home/cat/local/lib \
  -ldatachannel -lrockchip_mpp \
  $(pkg-config --cflags --libs libavcodec libavutil) -lpthread
# 独立编码基准（mpp_encoder_bench 复用 quality_ladder.cpp 的五档表）
g++ -std=c++17 -O2 -Wall -I/home/cat/local/include \
  -o /tmp/webrtc-build/mpp_encoder_bench mpp_encoder_bench.cpp quality_ladder.cpp \
  -lrockchip_mpp -lpthread
g++ -std=c++17 -O2 -Wall -I/home/cat/local/include \
  -o /tmp/webrtc-build/x264_encoder_bench x264_encoder_bench.cpp \
  $(pkg-config --cflags --libs libavcodec libavutil) -lpthread
# receiver（仅 libdatachannel）
g++ -std=c++17 -O2 -Wall -I/home/cat/local/include \
  -o /tmp/webrtc-build/webrtc_receiver webrtc_receiver.cpp \
  -L/home/cat/local/lib -Wl,-rpath,/home/cat/local/lib \
  -ldatachannel -lpthread
```

宿主机（VM）上跑弱网控制器单测：

```bash
cd src
g++ -std=c++17 -O2 -Wall -o /tmp/ql_test quality_ladder_test.cpp quality_ladder.cpp
/tmp/ql_test     # quality_ladder tests: all passed
```

## 运行

```bash
# 启动发布端（浏览器打开 http://<board>:8081/viewer.html）
/tmp/webrtc-build/webrtc_publisher \
  --web-root /tmp/webrtc-src/web --results-dir /tmp/webrtc-results/run \
  --summary /tmp/webrtc-results/run/summary.json \
  --ws-port 8080 --http-port 8081 --seconds 200 --no-adaptive

# 四个观众 + 第 5 个被拒绝 + 1 个离开后新观众 + PLI（场景 A）
OUT=/tmp/webrtc-results/t04a BIN=/tmp/webrtc-build/webrtc_publisher \
  WEB=/tmp/webrtc-src/web CHROME=/usr/lib/chromium/chromium \
  bash scripts/run_board_bench.sh a
# 同理：b（ICE restart + 重建）、c（自适应循环）、d（x264 兜底）
bash scripts/run_board_bench.sh b
bash scripts/run_board_bench.sh c
bash scripts/run_board_bench.sh d

# 接收端 PLI → IDR
OUT=/tmp/webrtc-results/receiver2 bash scripts/test_receiver_pli.sh

# 独立编码基准
cd /tmp/webrtc-build
taskset -c 4-7 ./mpp_encoder_bench --reconfig-seconds 2 --json /tmp/webrtc-results/wb/sweep.json
taskset -c 0-3 ./x264_encoder_bench --width 640 --height 360 --fps 20 --bitrate 1500000 --seconds 20 --json /tmp/webrtc-results/x264_640.json
```

发布端参数：`--encoder mpp|x264`、`--width/--height/--fps/--bitrate/--gop`、`--max-viewers 4`、`--max-queue-bytes`、`--no-split`、`--no-adaptive`、`--seconds N`（0 不限时）。`/status` 返回当前编码参数、观众列表与 IDR/PLI 计数；浏览器 `POST /result` 回传观众结果 JSON。板端 Chromium 从启动到页面加载约 26 s，脚本用 `/status` 与结果文件状态等待而不是固定 sleep。

## 各场景结果

| 场景 | 关键结果 | 证据 |
|---|---|---|
| A 四观众 | 142.3 s，4264 帧 / 148 关键帧，29.98 fps，4141.7 kbps，首包 68.2 ms，编码 p50 33.4 / p95 44.8 ms；a1–a3、a6 均 `playable=true`、1536×864、packetsLost 0；a5 `rejected=true` | `raw/webrtc_a_*.json` |
| B ICE restart | `attempted=true, ok=false, error="Invalid ICE settings from remote SDP"`；重建后 `recovered_ms=1201`，719 帧可播 | `raw/webrtc_b_ice_restart.json` |
| C 自适应 | 163.1 s，启动无反馈先降 L2，合成坏报告 L2→L3→L4，好报告 L4→L3→L2→L1→L0，停止报告后 L0→L1→L2 封顶；10 次 `on_reconfig` IDR，最终 1024×576@15 2 Mbps | `raw/webrtc_c_adaptive.summary.json` |
| D x264 兜底 | 71.1 s，19.98 fps，1504.7 kbps，编码 p50 4.3 ms，首包 14.8 ms，单核 CPU 47.7%（≈4 核 11.9%），640×360 浏览器可播 | `raw/webrtc_d_*.json` |
| 接收端 PLI | 446 帧 / 17 IDR，发布端 PLI→IDR 82 ms（接收端观测 90 ms），`first_au_key=true` | `raw/webrtc_receiver_pli*.json` |

## MPP 默认参数

在 `mpp_init` 之前必须将输入/输出 timeout 设为 non-block（async IO）；`split:mode=BY_CTU` 会挂起，用 `BY_BYTE` + `split:arg=8192` 并通过 cfg 键（旧 `MPP_ENC_SET_SPLIT` 已废弃并返回 -1）设置。分片后一帧多个 packet 用 `mpp_packet_is_soi/eoi` 拼 AU，读取用 `mpp_packet_get_pos()`。

```cpp
prep:width/height/hor_stride/ver_stride, prep:format=YUV420SP
rc:mode=CBR, rc:bps_target, rc:bps_min=15/16, rc:bps_max=17/16
rc:fps_in_num/out_num, rc:gop=1s, rc:max_reenc_times=0, rc:drop_mode=DISABLED
h264:profile=66, h264:level=40, h264:cabac_en=0, h264:trans8x8=0
h264:stream_type=0 (Annex-B), h264:constraint_set=(1<<16)|3
base:low_delay=1, split:out=LOWDELAY, split:mode=BY_BYTE, split:arg=8192
SPS 示例：000000016742c0288d8d5030036908000003000800000301e478402150
```

五档 sweep（2 s/档，合成滚动高熵 NV12）：

| 档位 | 目标 | 实测 fps | 实测 kbps | 编码 p50 | 重配→IDR |
|---|---|---|---|---|---|
| L0 | 1536×864@30 4.0 Mbps | 27.80 | 4468 | 15.1 ms | — |
| L1 | 1280×720@21 2.8 Mbps | 19.76 | 3146 | 23.1 ms | 48.8 ms |
| L2 | 1024×576@15 2.0 Mbps | 14.39 | 2054 | 33.3 ms | 49.5 ms |
| L3 | 896×512@11 1.4 Mbps | 10.81 | 1620 | 45.5 ms | 58.4 ms |
| L4 | 768×432@10 1.0 Mbps | 9.92 | 1188 | 50.5 ms | 59.8 ms |

独立 `leakcheck`（150 帧 / 5 IDR）：29.54 fps、4221 kbps、首包 20.2 ms、p50 15.1 ms、NAL 分布 1:308 / 5:560 / 6:20 / 7:10 / 8:10，无 dropped puts。

## 软件兜底 libx264

`libavcodec` API，`preset=veryfast`、`tune=zerolatency`、`x264-params=repeat-headers=1:annexb=1:scenecut=0`；必须在 private options 设 `profile=baseline` 才得到 Constrained Baseline（只设 `ctx->profile` 会得到 High）。AVFrame 复用时每帧重置 `pict_type`，否则每帧都是 I 帧。

| 档位 | 实测 fps | 实测 kbps | 编码 p50 / p95 / max | 启动→首包 | CPU（单核百分比） |
|---|---|---|---|---|---|
| 640×360@20 1.5 Mbps | 20.04 | 1507 | 8.7 / 11.1 / 15.0 ms | 35.8 ms | 41.3% |
| 768×432@15 2.0 Mbps | 15.04 | 2010 | 12.4 / 16.0 / 17.7 ms | 35.6 ms | 46.0% |

板端场景 D（`taskset -c 0-3`、WebRTC 推流）单核 CPU 47.7%（≈4 核 11.9%，由 `/proc/<pid>/stat` 的 ticks 差值 / CLK_TCK / 40 s 计算），浏览器首帧 0.143 s、798 帧无错误；首帧远低于 ≤5 s 预算。系统 `/usr/bin/ffmpeg` 没有 libx264，必须链接 `/home/cat/local` 的 FFmpeg 6.1.6。

## WebRTC 配置与限制

- 编码协商：从浏览器 offer 的 H.264 PT 中选 108（`profile-level-id=42e01f;packetization-mode=1`），`Description::Video(mid, SendOnly)`，`addH264Codec` 自动带 `nack` / `nack pli` / `goog-remb`；用 offer 的 `a=mid` 对齐本地 track，过滤 UDP/component 1/非 `.local` 远端 candidate 最多 12 个。
- RTP 时间戳由采集 SOF 单调时钟 × 90000 派生；`H264RtpPacketizer`（Annex-B）、`RtcpSrReporter`（约 1 s）、`RtcpNackResponder`（512 包）、`PliHandler` → `requestIdr`；主操作员观众（`role=primary`）经 `av-control` 上报 e2e 驱动编码器，次要观众不驱动。
- 每观众独立 PeerConnection/发送队列，新观众和 PLI/FIR 触发全局 IDR；观众断开只清理自身，不触碰共享编码器。
- ICE restart 硬限制：libdatachannel 0.24.1 内置 libjuice 拒绝带新 `iceUfrag` 的远端描述（`ICE restart is not supported`），C++ 层抛 `Invalid ICE settings from remote SDP`；`PeerConnection` 无 `restartIce` API。本实现走完整 PeerConnection 重建 + 新 IDR，实测 1.2 s 恢复；该限制如实作为结论，不能称“ICE restart 通过”。
- 浏览器没有向接收端视频 track 主动发 PLI 的 JS API（`requestKeyFrame` 在 Chromium 151 不可用），PLI→IDR 用 `webrtc_receiver` 实测（发布端 82 ms、接收端 90 ms）。
- 板端 Chromium 需 `--headless=new --no-sandbox --disable-gpu --autoplay-policy=no-user-gesture-required --disable-features=WebRtcHideLocalIpsWithMdns --allow-loopback-in-peer-connection`；页面加载约 26 s。Chromium 本地 H264 MP4 播放与 `VideoDecoder.isConfigSupported({codec:"avc1.42e01f"})` 均已验证 supported。
- 部署校验：兜底需要带 libx264 的 FFmpeg，缺失应视为部署错误（票 22）。
- 未实测边界：Edge 未在板端跑过（板端只有 Chromium 151，Edge amd64 包与板端传输失败），互通性按 Chromium/Edge 同源 H.264 WebRTC 栈推断；弱网场景 C 由 `inject=cycle` 合成 e2e 报告驱动，不是 netem 真实链路；发送队列溢出分支（只丢非关键帧并请求 IDR）在所有实测中未触发。
