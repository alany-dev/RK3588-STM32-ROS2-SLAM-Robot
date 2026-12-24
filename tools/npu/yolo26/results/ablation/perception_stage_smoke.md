# 票 19 业务感知阶段板端冒烟（PerceptionStage + 真 RKNN/RGA）

日期：2026-12-24。对象：`robot_webrtc::av::PerceptionStage`（worktree `ticket-19-av-perception`，commit 见分支 HEAD），
在 RK3588 板上用真实 `librknnrt 2.3.2` + `librga 2.2.0` 运行，无 ROS、无相机：合成 1536×864 NV12 源以 30 fps 产生 `FrameLease`，
阶段按 `target_fps=10`（stride=3）抽取并投 seg/depth 两个模型，2+2 context、AUTO core、`rknn_dup_context`。

## 口径

- `system_ms` = 本 harness 中 frame 进入 `offer()` 的时刻（合成 timestamps，**未含 V4L2 SOF→DQ 约 16.4 ms 与 EIS warp 约 1.9–2.3 ms**）到 join 完成/交 sink；真实链路还要加约 18–20 ms 固定开销。
- `model_max_ms` = 同帧 max(seg 完成, depth 完成) − submit，统计口径同 `perception-10hz-budget.md`。
- 模型：`/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn`、`yolo26n-depth-rk3588.rknn`（票 01 FP16 基线）。
- 构建与运行（板端 `/home/cat/work/npu-bench/t19-av/`，`flock /tmp/t19_npu.lock` 保护 NPU）：

```bash
g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
  tools/npu/yolo26/perception_board_smoke.cpp src/av/perception/*.cpp \
  src/av/frame/frame_pool.cpp src/av/frame/frame_meta.cpp \
  src/common/metrics/latency_stats.cpp src/common/time/clock.cpp \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
  -o perception_board_smoke
./perception_board_smoke --seconds 5 --target-fps 10 --adaptive 0 --seg-cores auto,auto --depth-cores auto,auto --json out/smoke_n_fp16_2p2_auto.json
./perception_board_smoke --seconds 8 --target-fps 10 --adaptive 1 --seg-cores auto,auto --depth-cores auto,auto --json out/smoke_n_fp16_adaptive.json
```

`gen/robot_webrtc/features.hpp` 需 `ROBOT_WEBRTC_HAVE_RKNN 1`、`ROBOT_WEBRTC_HAVE_RGA 1`。

## 结果（FP16 基线 n-seg + n-depth，2+2 AUTO，window=4，ring=4）

| 运行 | offered / dispatched / published | 失败/超时/丢帧/过期 | system p50 | system p95 | system p99 | model_max p95 | seg run p50/p95 | depth run p50/p95 | RGA seg/depth p50 |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| adaptive=0，5 s（`raw/ablation/perception_smoke/smoke_n_fp16_2p2_auto.json`） | 150 / 50 / 50 | 0 / 0 / 0 / 0 | 141.485 ms | 173.381 ms | 177.607 ms | 173.235 ms | 65.788 / 105.934 ms | 138.741 / 170.517 ms | 3.270 / 2.082 ms |
| adaptive=1，8 s（`raw/ablation/perception_smoke/smoke_n_fp16_adaptive.json`） | 240 / 80 / 80 | 0 / 0 / 0 / 0 | 140.565 ms | 169.222 ms | 215.765 ms | 169.187 ms | 64.335 / 104.990 ms | 137.824 / 165.628 ms | — |

两次运行 `in_flight_peak` 2–3、`ring_peak_in_use` 2–3（≤ ring/window 4），`window_full_drops=0`、`ring_full_drops=0`、`inbox_replaced=0`、
`seg_failed=0`、`depth_failed=0`、`join_timeouts=0`、`stale_results=0`；`degrade_level=0`（adaptive 运行未触发持续 3 s 的压力窗口，未降级）。

## 契约校验（真实 RKNN 零拷贝原生输出，由 `rknn_model.cpp` 校验并复制）

- seg：`output0 dims=[1,116,8400] type=fp16 bytes=1948800`；`output1 dims=[1,160,160,32] type=fp16 bytes=1638400`（与票 01 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 一致）。
- depth：`output0 dims=[1,768,768,1] type=fp16 bytes=1179648`。
- 50/50 帧 `seg_ok=true`、`depth_ok=true`、`depth_valid=true`；`InputTransform`：seg 640×640 letterbox（1536×864→640×360，pad_top=140），depth 768×768 stretch。

## 结论

1. 业务链路（EIS consumer → 有界输入/帧环 → stride=3 → 每模型 2 context 的 WorkerPool（RGA→RKNN）→ 同帧 join → TTL/sink）在板上真实跑通，
   10 Hz 节拍 50/80 帧全部完成，RGA/内存/丢帧计数正常。
2. FP16 n-seg+n-depth 的 model 段 p95 约 169–173 ms（depth 单帧 p50 138.7 ms 为临界路径），**不满足 100 ms 硬门槛**；
   即使不计采集/EIS 约 18–20 ms，system p95 也已 ~170 ms。与票 01 的 132.5 ms 单 depth 数据一致，说明必须靠 INT8/rect/nearest/剪枝蒸馏降低 depth 延迟。
3. 本结果只证明调度/契约/正确性，不作为选型结论；模型矩阵（seg/depth 主线与剪枝蒸馏候选）见各自子报告。
