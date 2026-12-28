# 时延测量基准（票 05）

票 05 要求「时延测量经合成注入 50/100 ms 验证误差 ≤±10 ms，并记录 240 fps 物理对照方案与误差界」。本目录是一个独立的测试发布端 + 浏览器测量页，用**注入延迟**这一已知量去检验整条测量链是否把它量回来。

板端：LubanCat-5（RK3588，Ubuntu 24.04.5，Chromium 151 headless），libdatachannel 0.24.1，libx264 6.1.6（`/home/cat/local`）。原始结果在 `results/raw/`，汇总在 `results/injection_summary.json`。

## 结论速览

| 项目 | 结果 |
|---|---|
| 阶梯注入（同一进程内切档，切档后 5 s settle 过滤） | 正向 30 fps：50 ms → **−2.49 ms**，100 ms → **−3.26 ms**；反向 30 fps：**−2.59 / −1.77 ms**；正向 60 fps：**+0.85 / +0.66 ms**（括号内为相对 0 ms 档的均值差减注入值） |
| 验收判定 | 3 个 settle 后的阶梯 run 共 6 个注入档误差 **≤ 10 ms，达标**；均值误差最大 −3.26 ms，中位数误差最大 −2.59 ms |
| 注入实际值 | 50 ms 档实测 p50 50.34/50.36/50.26 ms，100 ms 档 100.45/100.38/100.27 ms |
| 时钟偏移不确定度 | 0.52–0.84 ms（settle 后三组；每 run 10 次 ping，`min_rtt/2 + spread`） |
| 测量开销（上界） | `instrumentation_us` 钩住 `broadcastAu`+`sendFrameTimes`+入队，每帧两钩合计 mean **0.311–0.458 ms**（settle 后三组），p50 15–17 µs；作为上界满足 <0.5 ms/帧。p95 为 0.596–0.904 ms，纯插桩（入队 + 感知调度）远小于此，`sendFrame` 本身占了尖峰 |
| 编码耗时 | x264 640×360 单帧 p50 4.4–4.9 ms（settle 后三组；早期 run 4.1–5.1 ms） |
| 单档 run（跨进程对照，不作为验收） | 30 fps：50 ms 档 +61.4/+53.1 ms，100 ms 档 +111.5/+99.9 ms —— **有一例超 10 ms**，说明跨 run 比较不满足验收，见下 |

## 为什么用单进程阶梯而不用多次单档 run

先做的 9 个单档 run（`results/raw/inj*.json`、`fps60_inj*.json`）每次都重新建 PeerConnection、重新估一次时钟偏移。同一档位两次 run 的 e2e 均值能差 3–8 ms（`inj0` 25.48 vs `inj0b` 28.65），折进档间差就会把 100 ms 档推到 +111.5 ms。这是帧捕获相位与跨 run 偏移漂移造成的系统性抖动，不是注入没被量到。

阶梯 run 还有一个坑：切档后 jitter buffer 会先吐旧延迟的帧，屏幕上旧档还会持续几秒。早期 `sched`/`sched_rev`/`sched60` 没有过滤，50 ms 档的 p95 被旧档样本拉高（如 `sched_rev` 131.6 ms）。`viewer.html` 现在按 `injChanges` 丢掉切档后 `settle_ms`（默认 5000）内的样本，结果写在 `e2e_by_inject`，并回传 `settle_ms`/`inj_changes`；`results/raw/sched2*.json` 就是过滤后的重测。未过滤的旧 run 仍留在 `raw/` 里作记录，汇总里标 `settled: false`，不用于验收。

阶梯注入（`--schedule`）把 0/50/100 ms 放在**同一个进程、同一段帧律、同一个时钟偏移估计**下，档间唯一变量就是注入延迟。三种阶梯（正向、反向、60 fps）都独立落在 ±10 ms 内，所以验收以阶梯结果为准，单档 run 作为抖动边界证据保留。

## 目录

- `latency_math.hpp` — 纯 C++17 时延数学：RTP 90 kHz 换算与 32 位回绕展开、时钟偏移滤波、滑窗分段统计、e2e 与对齐量公式。
- `latency_math_test.cpp` — 上述原语的确定性单测（VM 与板端都能跑）。
- `latency_probe.cpp` — 测试发布端：WebSocket 信令 + 静态 HTTP + 每观众 PeerConnection/H.264 track + `av-control` DataChannel + 合成感知消息 + 注入调度。
- `web/viewer.html` — 测量页：rVFC + `rtpTimestamp` 关联、ping/pong 时钟偏移、e2e/对齐/注入分档统计，结果 POST 回发布端。
- `web/min.html` — 仅验证页面起得来与信令连通的最小页。
- `results/raw/` — 9 个单档 run + 3 个 settle 后的阶梯 run（`sched2*`）+ 3 个未过滤的早期阶梯 run（`sched`/`sched_rev`/`sched60`）的 viewer 结果与 publish 端 summary。
- `summarize.py` — 从 `results/raw/` 重建 `results/injection_summary.json`（`python3 tools/webrtc/latency/summarize.py`）。
- `results/injection_summary.json` — 机器可读汇总（`latency-injection-summary-v1`）。

## 测量约定（与票 14 一致的符号）

- 机器人时钟：`CLOCK_MONOTONIC` 微秒；浏览器时钟：`performance.now()` 毫秒。
- 时钟偏移 `offset = robot_mono_ms − browser_perf_ms`，由 `av-control` 上每秒一次 ping/pong 估计：保留最近 10 个样本、只留 `rtt ≤ 1.5·min_rtt`、取中位数，不确定度 `= min_rtt/2 + spread`。
- 端到端 `e2e = expectedDisplayTime + offset − capture_mono`（`requestVideoFrameCallback` 的 `expectedDisplayTime` 是浏览器时钟，capture 是机器人时钟）。
- 对齐量 `Δ_align = t_v − t_c`，负值钳到 0（等匹配帧，不预测未来帧）。
- 帧身份：`rtp_ts = (capture_mono_us × 9 / 100) & 0xFFFFFFFF`（90 kHz，约 11.1 µs/tick，回绕周期约 13.3 h；本基准的阶梯 run 最长 170 s，不会回绕）。浏览器用 rVFC 的 `metadata.rtpTimestamp` 直接查帧。

## 运行

```bash
# 板端编译（需要 libdatachannel + FFmpeg/libx264 与 src/ 下的 x264_encoder.hpp / nv12_pattern.hpp）
g++ -std=c++17 -O2 -Wall -Wextra -I. \
  $(PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig pkg-config --cflags libavcodec libavutil) \
  -o latency_probe latency_probe.cpp -L/home/cat/local/lib -Wl,-rpath,/home/cat/local/lib \
  -ldatachannel $(PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig pkg-config --libs libavcodec libavutil) -lpthread

# 单测（不依赖板端库）
g++ -std=c++17 -O2 -Wall -Wextra -o latency_math_test latency_math_test.cpp && ./latency_math_test

# 发布端：0–55 s 无注入，55–110 s 注入 50 ms，110 s 起注入 100 ms
./latency_probe --web-root ./web --results-dir /tmp/latency-results \
  --ws-port 8092 --http-port 8093 --schedule "0:55,50:55,100:200" \
  --ai-ms 160 --seconds 170 --fps 30 --gop 30 --name sched \
  --summary /tmp/latency-results/sched.summary.json

# 浏览器端（headless 启动约 26 s，务必给足等待时间）
/usr/lib/chromium/chromium --headless=new --no-sandbox --disable-gpu \
  --autoplay-policy=no-user-gesture-required --allow-loopback-in-peer-connection \
  --user-data-dir=/tmp/chrome-lat-sched \
  "http://127.0.0.1:8093/viewer.html?auto=1&seconds=120&name=sched&ws_port=8092&http_port=8093&warmup=8"
```

`--schedule` 的格式是 `注入毫秒:持续秒数,...`，按累计时长切档；`viewer.html` 按每帧 `frame_time` 消息里的 `inj` 字段分组给出 `e2e_by_inject`，并丢弃每次切档后 `settle_ms` 内的样本（URL 参数 `settle_ms`，默认 5000）。

一个阶梯 run 在板端约 150 s（Chromium 启动 + 首帧约 26 s，viewer 采 120 s，发布端 `--seconds 170` 留余量）；三组 settle 重测连续跑完约 7.5 min（`sched2` 12:58:02 → `sched2_60` 13:05:46，按 viewer `started_at` 与文件时间核对）。

## 240 fps 物理对照方案与误差界

合成注入只能验证「测量链 + 时钟对齐」本身；真实相机链路（曝光、EIS、MPP 编码、显示）必须用 240 fps 物理对照来量。方案与误差界如下，**本次未实拍**。

**方案**

1. 外部 240 fps 相机正对机器人屏幕，同框拍下「机器人自身补光灯变化」与「屏幕上感知框出现的帧」。
2. 机器人侧以一个已知事件（例如切换一块白块的时刻）作为时间基准，记录触发帧的 `capture_mono_us`；屏幕侧以感知框首次出现作为显示事件。
3. 240 fps 下每帧 4.167 ms，逐帧对齐即可得到端到端延迟，重复 N 次取中位数并使用 IQR 报告离散度。

**误差界**

| 来源 | 大小 | 说明 |
|---|---|---|
| 相机帧周期量化 | ±2.083 ms | 事件落在帧采样间隔内，最坏 ±半帧 |
| 两个事件各自量化 | 最坏 ±4.167 ms | 两个事件分属不同采样帧时，差值最坏偏 ±1 帧 |
| 曝光时间 | 与曝光时长同量级 | 快门不短于 1/240 s 时应按曝光中点修正 |
| 卷帘读出 | 与行读出时间同量级 | 需固定事件在同一行带内或按行号修正 |
| 屏幕扫描输出 | 与屏幕刷新周期同量级 | 显示事件以「扫描到该行」为准 |

**达标条件**：重复 N ≥ 30 次，中位数误差 ≤ ±10 ms，且 IQR 不超过 ±5 ms；超出说明存在未建模的帧律或调度抖动，应回到合成注入链路继续定位。该方案的误差界要求 240 fps 相机，60/120 fps 相机（±8.3/±4.2 ms 量化）不足以支撑 ±10 ms 的验收。

## 局限

- 合成视频是 x264 编码的测试图案，不是真实 MPP 编码 + EIS 链路；本基准验证的是测量方法，不是生产管线的绝对时延。
- 验收证据是 3 个 settle 后的阶梯 run（6 个注入档），单档 run 与未过滤的早期阶梯 run 只作对照；它们之间的差就是跨 run 偏移漂移与切档残留，别把它们当独立重复。
- 板端 Chromium headless 启动 + 首帧约 26 s，`--seconds` 必须留足余量，否则会拿到 0 结果并且看不出是 JS 错误。
- 240 fps 物理对照只给出方案与误差界，尚无实拍数据；票 21 的完整时延测量实现仍在其自身票内。

## 票 21：生产时延链路与 240 fps 物理对照分析

票 21 在现有基准之上把同一套时延口径接入生产链路：AV `media_stats` 1 Hz 广播包含最近 5 s 的视频各段（新增 `send`，`send_queue` 不再占位为 0）、最近 30 帧紧凑帧表、`browser_e2e.e2e_ms` 分位、clock offset±uncertainty、真实 AI 分支分段（dispatch/seg_prepare/seg/depth_prepare/depth/join/postprocess/tracking/fusion/compensation/publish/total）与独立音频/控制口径；Web 控制台用 rVFC `rtpTimestamp` 直接算 `Δ_align`，e2e 面板按 p95 >200 ms 黄、>300 ms 红提示。实现说明和板端证据见 `tools/webrtc/ticket21/README.md` 与 `tools/webrtc/results/ticket21_latency_board.json`。

**物理对照分析器**（实拍数据由外部 240 fps 相机提供；本机/板端无该相机）：

```bash
# 输入 JSON：{"fps":240,"observations":[{"led_event_frame":100,
#   "display_event_frame":124,"estimated_e2e_ms":103.0,
#   "led_offset_ms":0.0,"display_offset_ms":0.0}, ...]}
python3 tools/webrtc/latency/physical_compare.py observations.json --out result.json
python3 -m unittest tools/webrtc/latency/physical_compare_test.py   # 5 项确定性自测
```

分析器按 `physical_ms = (display_event_frame − led_event_frame) × 1000/fps + display_offset_ms − led_offset_ms` 计算物理时延，`error_ms = estimated_e2e_ms − physical_ms`；`passed` 要求 N≥30 且 |误差中位数| ≤1 帧（240 fps 为 4.1667 ms），同时报告票 05 的 |中位数| ≤10 ms 且 IQR ≤5 ms 文档门限。曝光时长、卷帘行读出与屏幕扫描输出属于未建模误差，必须在输入中按实测硬件给修正量，分析器不会自动臆造。

**实拍状态（2026-12-28 16:22 复核）**：板端 LubanCat-5 的 IMX415 相机与 MPU6050 已通过合并 DTB 恢复（`/dev/video11 rkisp_mainpath`，`/dev/i2c-3` 0x68；见 `tools/webrtc/ticket21/results/camera_imu_bringup_board.json`），display-subsystem 也可绑定但无显示器接入（DP-1/HDMI-A-1/HDMI-A-2 disconnected）；本机与板端仍无 240 fps 参考相机、同框实拍素材或录像，因此**没有真实 240 fps 观测数据，不能声称物理对照实测达标**；已交付可复现分析器、自测与明确的缺失项。合成注入的 60 fps 10 分钟连续运行与浏览器面板验证见票 21 证据。
