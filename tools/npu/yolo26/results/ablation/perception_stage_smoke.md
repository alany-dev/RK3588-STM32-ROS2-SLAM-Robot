# 票 19 业务感知阶段板端冒烟（PerceptionStage + 真 RKNN/RGA）

日期：2026-12-24。对象：`robot_webrtc::av::PerceptionStage`（worktree `ticket-19-av-perception`），
RK3588 板上真实 `librknnrt 2.3.2` + `librga 2.2.0`，无 ROS、无相机：合成 1536×864 NV12 源以 30 fps 产生 `FrameLease`，
阶段按 `target_fps=10`（stride=3）抽取并投 seg/depth 两个模型；`rknn_dup_context` 关闭（见 §4 的 WP0 发现），每 worker 独立 context。

## 1. 口径与构建

- `system_ms` = 本 harness 中 frame 进入 `offer()` 的时刻（合成 capture_ts，**未含 V4L2 SOF→DQ 约 16.4 ms 与 EIS warp 约 1.9–2.3 ms**）
  到 join 完成/交 sink；真实节点里 `FrameMeta.capture_ts_mono_ns` 是 SOF，因此真机 `perception.system_ms_*` 会自动包含 DQ+EIS。
- `model_max_ms` = 同帧 max(seg 完成, depth 完成) − submit（含队列等待，不含 CPU 后处理）。
- 模型（板端）：n-seg FP16 640 `/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn`（SHA 51be89fe…）；
  n-depth INT8 640×480 rect `/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn`（SHA 5b12e541…）；
  n-depth INT8 768 `n_depth_768_stretch_int8_c32_nyu.rknn`；n-depth FP16 768 `yolo26n-depth-rk3588.rknn`。
- 构建与运行（板端 `/home/cat/work/npu-bench/t19-av/`，每次 NPU 运行均 `flock /tmp/t19_npu.lock`）：

```bash
g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
  tools/npu/yolo26/perception_board_smoke.cpp src/av/perception/*.cpp \
  src/av/frame/frame_pool.cpp src/av/frame/frame_meta.cpp \
  src/common/metrics/latency_stats.cpp src/common/time/clock.cpp \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
  -o perception_board_smoke
# 6 s 运行示例（其余见 tools/npu/yolo26/perception_board_candidates.sh）
./perception_board_smoke --seconds 6 --adaptive 0 --seg-model $SEG \
  --depth-model $DEP640 --depth-input 640x480 --seg-workers 2 --depth-workers 2 \
  --seg-cores auto,auto --depth-cores auto,auto --json out/f2_sfp16_640x480int8_2p2.json
```

`gen/robot_webrtc/features.hpp` 需 `ROBOT_WEBRTC_HAVE_RKNN 1`、`ROBOT_WEBRTC_HAVE_RGA 1`。

## 2. 结果（原始 JSON：`results/raw/ablation/perception_smoke/`）

| 运行 | 模型组合（seg / depth） | 布局（workers / cores） | 完成帧 | 失败/丢帧/超时/过期 | system p50 | system p95 | system p99 | model_max p95 | seg run p50/p95 | depth run p50/p95 | RGA seg/depth p50 |
|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `smoke_n_fp16_2p2_auto.json`（5 s） | n-seg FP16 640 / n-depth FP16 768 | 2+2 AUTO | 50/50 | 0/0/0/0 | 141.485 | 173.381 | 177.607 | 173.235 | 65.788 / 105.934 | 138.741 / 170.517 | 3.270 / 2.082 |
| `smoke_n_fp16_adaptive.json`（8 s，adaptive=1） | 同上 | 2+2 AUTO | 80/80 | 0/0/0/0 | 140.565 | 169.222 | 215.765 | 169.187 | 64.335 / 104.990 | 137.824 / 165.628 | — |
| `final/f2_sfp16_640x480int8_2p2.json` | n-seg FP16 640 / n-depth INT8 640×480 rect | 2+2 AUTO | 60/60 | 0/0/0/0 | **62.929** | **76.112** | 98.931 | 75.975 | 59.110 / 61.005 | 39.692 / 71.912 | 2.281 / 3.034 |
| `final/f2_sfp16_640x480int8_1p1.json` | 同上 | 1+1（seg core2 / depth core0） | 60/60 | 0/0/0/0 | 64.710 | **66.217** | 140.464 | 66.141 | 61.380 / 61.734 | 36.875 / 39.201 | 2.738 / 2.722 |
| `final/f2_sfp16_640x480int8_1p2.json` | 同上 | 1+2（seg core2 / depth 0,1） | 60/60 | 0/0/0/0 | 65.661 | 73.510 | 96.947 | 73.430 | 61.510 / 61.974 | 39.684 / 69.308 | 3.555 / 2.757 |
| `final/f2_sfp16_640x480int8_2p2_rga1.json` | 同上（RGA 串行） | 2+2 AUTO，max_rga=1 | 60/60 | 0/0/0/0 | 73.561 | 77.404 | 102.860 | 77.267 | 60.161 / 64.582 | 68.916 / 72.559 | 1.718 / 3.816 |
| `final/f2_sfp16_768int8_2p2.json` | n-seg FP16 640 / n-depth INT8 768 | 2+2 AUTO | 60/60 | 0/0/0/0 | 78.077 | 106.954 | 119.394 | 106.934 | 61.919 / 102.162 | 74.374 / 74.860 | 2.852 / 2.251 |
| `final/f2_sfp16_768fp16_2p2.json` | n-seg FP16 640 / n-depth FP16 768 | 2+2 AUTO | 60/60 | 0/0/0/0 | 142.747 | 173.767 | 192.229 | 173.719 | 64.792 / 70.032 | 138.465 / 169.192 | 2.805 / 3.935 |
| `final/f3b_2p2.json`（**cache-sync 修复后**） | n-seg FP16 640 / n-depth INT8 640×480 rect | 2+2 AUTO | 60/60 | 0/0/0/0 | **62.672** | **64.317** | 76.988 | 64.169 | 59.902 / 60.773 | 39.916 / 40.326 | 1.875 / 3.027 |
| `final/f3b_1p1.json`（**cache-sync 修复后**） | 同上 | 1+1（seg core2 / depth core0） | 60/60 | 0/0/0/0 | **62.900** | **64.139** | 66.742 | 63.961 | 59.537 / 60.209 | 38.864 / 39.683 | 2.657 / 3.818 |

说明：
- 所有有效运行 `seg_ok == depth_ok == frames_published`，`window_full_drops = ring_full_drops = join_timeouts = stale_results = inbox_replaced = 0`，
  `degrade_level = 0`（adaptive 运行未形成持续 3 s 的压力窗口）。`in_flight_peak`/`ring_peak_in_use` ≤ 2（≤ window/ring 4）。
- 2+2 下 depth run 的 p95（72 ms）来自队列/共享核尾延迟；1+1 分核把 depth run p95 压到 39.2 ms，阶段 system p95 66.2 ms；
  但 1+1 的一次 system 尾到 140 ms（p99），单点长尾需系统联调复核。
- **cache-sync 修复后复测（f3b，2026-12-24 23:41，commit `1be2529`）**：二进制按修复后的 `rknn_model.cpp` 重编，两个候选配置均为 60/60、0 丢帧/超时/过期；
  2+2 AUTO system p50/p95 62.7/64.3 ms，1+1 分核 62.9/64.1 ms（p99 66.7–77.0 ms）。同晚第一次复测（f3）出现一次全模型同时变慢的
  瞬时抖动（2+2 p95 105.4 ms、1+1 depth run p50 70.8 ms），重跑后消失，判断为共享板瞬时干扰而非修复引入；f3b 为干净重复。
- 模型契约（由 `rknn_model.cpp` 校验并复制）：seg 2 输出 `[1,116,8400]` + `[1,160,160,32]` FP16（1,948,800 / 1,638,400 B）；
  depth 640×480 rect INT8 `[1,480,640,1]`（307,200 B，scale 0.074919，zp −128）；768 INT8 `[1,768,768,1]`（589,824 B）；
  depth FP16 `[1,768,768,1]`（1,179,648 B）。

## 3. 与 WP0 `pool+post` 的关系（100 ms gate）

WP0（`wp0_bench.md`，同一候选 n-seg FP16 + n-depth INT8 640×480、2+2 AUTO、window4、10 Hz、输入 1536×864 NYU 帧、**含 C++ seg 参考后处理**）：

| 口径 | model_max / e2e p95 | seg post | depth post | 说明 |
|---|---:|---:|---:|---|
| pool 无 post（`cand_640x480_2p2_auto_nopost.json`） | e2e p95 75.0 ms | — | — | 与上表 harness 的 76.1 ms 一致 |
| pool + post both（`cand_640x480_2p2_auto_post.json`） | model_max/e2e p95 **105.4 / 105.5 ms** | p50/p95 44.1 / 44.5 ms | p50/p95 4.6 / 20.6 ms | 100/100，0 丢帧，RSS 增量 134.2 MiB，NPU max 52.7 °C |
| 1+1 分核 + post both | e2e p95 388.9 ms | p50/p95 44.0 / 44.2 ms | p50/p95 4.5 / 6.7 ms | 单 seg context 的 run+post ≈102–103 ms，10 Hz 排队 |
| **优化 seg 后处理 + post both（2+2 AUTO）** | e2e p50/p95 **59.7 / 64.0 ms**（另一轮 63.2 / 105.3 ms） | p50/p95 **2.88 / 2.99 ms** | p50/p95 4.54 / 4.57 ms | Model mask、4 线程 A76、SIMD、可分离双线性、reuse；100/100，0 丢帧，RSS 增量 ~140 MiB，NPU max 41 °C（`results/raw/ablation/wp0/post_opt/pool_post_opt/`） |
| **优化 seg 后处理 + post both（1+1 分核）** | e2e p50/p95 **60.2 / 77.6 ms**（另一轮 64.0 / 68.6 ms） | p50/p95 **2.87 / 2.97 ms** | p50/p95 4.55 / 4.57 ms | 同上；单 seg context 的 run+post ≈60 ms，不再必然排队 |

结合本表 stage 口径（不含采集 DQ/EIS）：cache-sync 修复后候选的阶段延迟 64.1–64.3 ms；加上采集 DQ 16.4 ms + EIS warp ~2 ms 约 **83–85 ms**，
再加优化后的 seg 后处理 ~3 ms、depth 后处理 ~4.6 ms、3D/跟踪/发布 ~5 ms，**典型路径约 93–96 ms**，已落在 100 ms 边缘但**没有余量**；
实测 pool+post 在共享板瞬时干扰下仍出现过 105 ms 的 p95 尾部，1+1 分核的 p99 也到 92–140 ms。
**票 19 的 system p95 ≤100 ms 硬门槛仍未在完整系统上验证满足**：需要票 20 的 `av-perception` 发布联调（含真实 3D/跟踪/发布与 DQ/EIS）
+ 10 分钟稳定性/视频并发验证；当前只能给出“典型值 ~93–96 ms、尾部可能越界”的结论。

## 4. 两个板端实测坑与修复

1. **RGA `imfill` 在 dma-buf fd + RGB888 上返回 EINVAL**（`RGA_COLORFILL fail: Invalid argument`；`rga_letterbox_test` 同板复现
   `border_bad=179200`，即 640×640 的 140 行灰边全部未填）。此前 README/票 01 记录的“imfill 灰边 114 精确”在当前 librga 2.2.0 下无法复现。
   修复：`rknn_model.cpp` 不再调用 `imfill`；在源几何变化时用 CPU 将整个 RKNN 输入 mem 填成 114 并 `rknn_mem_sync(TO_DEVICE)`，
   之后每帧只让 RGA `improcess` 把缩放后的内矩形（640×360，pad_top=140）写进去。耗时仅在首次/几何变化时发生。
2. **`rknn_dup_context` + 零拷贝 native 输出不写 dup context 的输出（WP0 §10.1）**：dup=1 时只有 base context 有 seg 检测，
   标准 API 下 base/dup 完全一致。`PerceptionStageConfig::dup_context` 默认改为 false（每 worker 独立 `rknn_init`）；
   独立 context 2+2 的 RSS 增量仍在 WP0 的 134.2 MiB 内（≤256 MB）。

## 5. 结论

1. 业务链路（EIS consumer `offer` → 有界 inbox → stride=3 → AI 自有帧环 → seg/depth 独立 WorkerPool（RGA→RKNN 零拷贝）→ 同帧 join/TTL/sink）
   在板端真实后端跑通：候选组合 60/60 帧完成、契约正确、0 丢帧/超时/过期，降级梯级与 RGA 并发门单测覆盖。
2. 模型段已在 100 ms 边缘：n-seg FP16 640 + n-depth INT8 640×480 rect 的阶段 p95 66–76 ms（取决于布局），
   但 100 ms 硬门槛还差 **seg 参考后处理（44 ms → 需 3–5 ms）** 与采集/EIS/3D/跟踪/发布开销；10 分钟稳定、视频并发、30 Hz 探索未做。
3. n-depth INT8 768（精度 0.7729 不过、72.2 ms）与 FP16 基线（173 ms）均不作为交付候选；32 对齐的 16:9 rect（736×416/768×448/640×352）
   精度不过；**640×480 rect 是当前唯一同时过精度（4:3：0.7848/15.91%；16:9 模拟：0.8035/14.71%）与模型段预算的 depth 候选**。
