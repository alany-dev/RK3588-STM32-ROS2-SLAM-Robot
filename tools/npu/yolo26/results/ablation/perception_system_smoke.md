# 票 20 融合感知系统冒烟（PerceptionStage + PerceptionProcessor + av-perception 编码 + 视频并发）

日期：2026-12-26。对象：`ticket-20-av-perception` worktree 的 `PerceptionStage`（票 19 调度/双模型 RKNN/RGA）+
`PerceptionProcessor`（seg decode / ByteTrack / depth decode / metric3d 后处理 / 2D-3D 融合 / 发布时位姿补偿 /
`av-perception` 二进制编码）以及并发 MPP `EncodeStage`。板端 LubanCat-5（RK3588，Linux 6.1.172，Ubuntu 24.04.5），
真实 `librknnrt 2.3.2` + `librga 2.2.0` + Rockchip MPP，无 ROS、无相机、无 V4L2 设备；合成 30 fps NV12 源以
30 fps 写入 FramePool（16 个 CMA DMA-BUF 槽，`/dev/dma_heap/cma`），阶段按 `target_fps=10`（stride=3）抽取。
模型沿用票 19 选型：seg = `/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn`（n-seg FP16 640 letterbox，
SHA 51be89fe…）；depth = `/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn`
（n-depth INT8 640×480 stretch，NYU32 校准，SHA 5b12e541…）。2+2 workers、每 worker 独立 context（`dup=0`）、
`seg_cores=auto,auto`、`depth_cores=auto,auto`、`max_rga=2`、`adaptive=0`。

## 1. 口径与构建

- **计时口径**：`publish_ms_*` = `FrameMeta.capture_ts_mono_ns`（采集 SOF）→ `av-perception` 序列化完成（codec 返回）；
  包含 stage 模型段/join、ByteTrack、深度解码/网格、平面/3D/速度、发布时补偿、消息编码。`system_ms_*` = stage
  capture SOF→join 完成。`join_ms_*` = submit→join 完成；`model_max_ms_*` = submit→max(seg 完成, depth 完成)。
  `publish_ms_*` 的分阶段耗时由 processor 统计（seg/depth/track/plane/target/speed/compensation/codec，均 ms p95）。
- **SOF 回填（无相机）**：板上没有 `/dev/video11` 相机，合成源在写入 FrameLease 时产生时间戳。为了让
  `capture_ts_mono_ns` 对应 V4L2 SOF 而不是 DQ 时刻，smoke 把 `capture_ts_mono_ns` 相对实际 offer 时刻回填
  `--sof-offset-ms`：EIS bypass 口径用 **16.4 ms**（票 02 实测 1080p30 V4L2 SOF→DQ p50 16.3714 ms，EIS bypass 无 warp）；
  EIS 元数据口径用 **18.3 ms**（16.4 + 票 02 实测 EIS GPU warp p50 1.9107 ms；本 harness 不执行真实 EIS warp，
  只注入 `meta.eis.valid/k_stab/virtual_rotation/source_crop/lookahead_frames=0` 验证 `k_stab` 路径）。实际 offer 时间
  仍用于 stage/encode 的队列与延迟统计。
- **构建**（板端 `/home/cat/work/npu-bench/t20-av/`；`gen/robot_webrtc/features.hpp` 设
  `ROBOT_WEBRTC_HAVE_RKNN=1`、`ROBOT_WEBRTC_HAVE_RGA=1`、`ROBOT_WEBRTC_HAVE_MPP=1`）：

```bash
g++ -O2 -std=c++17 -march=armv8.2-a+fp16 -Iapp/src/robot_webrtc/include -Igen \
  -I/home/cat/.local/include -I/usr/include/rga \
  tools/npu/yolo26/perception_system_smoke.cpp \
  app/src/robot_webrtc/src/av/perception/*.cpp \
  app/src/robot_webrtc/src/av/frame/{frame_pool,frame_meta,dma_buffer}.cpp \
  app/src/robot_webrtc/src/av/encode/{encode_stage,encoded_frame_queue,mpp_video_encoder}.cpp \
  app/src/robot_webrtc/src/common/json/json_object.cpp \
  app/src/robot_webrtc/src/common/metrics/latency_stats.cpp \
  app/src/robot_webrtc/src/common/time/clock.cpp \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lrockchip_mpp -lpthread \
  -o perception_system_smoke
# 每个 NPU 运行前加 flock /tmp/t19_npu.lock；测量前清理板上残留测试进程
```

- **CPU 亲和默认值（票 20 修改）**：workers `4,5,6,7`（A76），dispatcher/joiner（control）`5`（A76）。原因见 §4：
  票 20 把后处理/融合/编码放在 joiner 线程；joiner 落 A55 时 1080p 10s publish p95 95.6 ms（未回填 SOF），落 A76 核 5
  后 76.5 ms（同一帧率/同帧源，未回填 SOF）。模型 worker 仍占满 4 个 A76 核（4/5/6/7），worker 按 index 轮转。
- **原始结果**：`tools/npu/yolo26/results/raw/ablation/perception_system/`：
  `soak_t20_1080_concurrent_sof16p4.json`、`baseline_1080_encode_60s.json`、`eis_meta_1536_concurrent_60s.json`。

## 2. 主验收：10 分钟 1080p EIS-bypass 几何 + 视频并发（SOF 回填 16.4 ms）

命令（源帧为 1536×864 转 1920×1080 的 COCO 图像 NV12，含 1 个动态目标；全 0 源不触发检测）：

```bash
flock /tmp/t19_npu.lock ./perception_system_smoke --seconds 600 \
  --encode-mode concurrent --width 1920 --height 1080 \
  --fx 1500 --fy 1500 --cx 960 --cy 540 --sof-offset-ms 16.4 \
  --nv12-file out/coco/000000054164_1080.nv12 \
  --json out/soak_t20_1080_concurrent_sof16p4.json
```

| 项 | 实测（600 s，18000 源帧 / 30 fps；6000 调度帧 / 10 Hz） |
|---|---:|
| frames offered / dispatched / joined / published | 18000 / 6000 / 6000 / **6000** |
| seg_ok / depth_ok | 6000 / 6000 |
| window_full_drops / ring_full_drops / join_timeouts / stale_results / inbox_replaced | 0 / 0 / 0 / 0 / 0 |
| degrade_level / degrade_escalations / active_stride | 0 / 0 / 3 |
| processor_frames_published / depth_valid_frames / depth_missing_frames / depth_recovery_resets | 6000 / 6000 / 0 / 0 |
| processor_seg_decode_failures / depth_decode_failures | 0 / 0 |
| processor_active_objects / lost_objects / objects_with_3d | 6000 / 0 / 6000 |
| processor_objects_compensated / predicted / live_draw | 6000 / 0 / 0 |
| processor_messages_degraded / masks_dropped / objects_dropped / depth_downsampled | 0 / 0 / 0 / 0 |
| processor last / max message bytes | 45625 / **45630**（≤65536） |
| **publish_ms** p50 / **p95** / p99 / max | 89.634 / **93.585** / 94.085 / 100.764 |
| system_ms（SOF→join，含 16.4 回填）p50 / p95 / p99 / max | 79.821 / 83.729 / 84.272 / 90.948 |
| join_ms p50 / p95 / max | 63.404 / 67.300 / 74.535 |
| model_max_ms p50 / p95 / p99 / max | 63.395 / 67.290 / 67.853 / 74.525 |
| seg_run_ms p50 / p95 / max | 58.008 / 60.943 / 67.820 |
| depth_run_ms p50 / p95 / max | 37.484 / 40.260 / 40.411 |
| seg_prepare_ms p50 / p95 | 4.353 / 6.313 |
| depth_prepare_ms p50 / p95 | 6.233 / 6.321 |
| **分阶段 CPU（ms p50 / p95）** | |
| seg decode（Model mask，4 A76 线程；调用线程在 A76 核 5） | 1.849 / 1.877 |
| depth decode + 网格下采样 + 发布深度 | 6.036 / 6.067 |
| ByteTrack | 0.007 / 0.008 |
| 路面 RANSAC | 0.457 / 0.474 |
| mask 深度 / hybrid / r 推回 | 0.279 / 0.287 |
| Theil–Sen 速度 | 0.019 / 0.021 |
| 发布时位姿补偿 | 0.013 / 0.015 |
| `av-perception` 编码 | 0.296 / 0.324 |
| 视频并发 MPP EncodeStage：offered / encoded / popped | 18000 / 18000 / 18000 |
| encode dropped_input / put_failures / in_flight | 0 / 0 / 0 |
| encode latency p50 / p95 / max | 6.442 / 6.632 / 6.962 |

**结论：唯一硬门槛 SOF→`av-perception` 发布 p95 = 93.585 ms ≤ 100 ms（p99 94.085 / max 100.764 ms，均记录）。**
10 分钟 6000/6000 帧全成、0 丢帧/超时/过期/降级；深度每帧有效；ByteTrack 沿用同一 track（active 6000，lost 0）；
目标有 3D 并完成 capture→publish 位姿补偿（本帧为静止场景，`comp_mode=ego`、`predicted=0`）；消息 45.5 KB 未触及降级。

## 3. 视频并发对照（AI 满载 vs 仅编码）

- 仅编码基线（`--encode-mode baseline --seconds 60 --width 1920 --height 1080`，同源帧、同 30 fps、同 4 Mbps CBR）：
  1800/1800 帧编码/弹出，`dropped_input=0`、`put_failures=0`，encode latency p50/p95/max **6.300 / 6.767 / 8.376 ms**。
- 与 AI 并发（§2 10 分钟）：18000/18000 编码/弹出，`dropped_input=0`、`put_failures=0`，encode p95 **6.632 ms**。
- 并发下视频编码丢帧 **0%**（<1% 门槛），encode p95 增量 **−0.135 ms**（≤+5 ms 门槛；在噪声内，无回归）。

## 4. EIS 口径与 CPU 亲和性

- **EIS bypass（当前预标定口径）**：§2 使用 1920×1080 原始几何、`meta.eis.valid=false`，`K` 来自
  `perception_fx/fy/cx/cy`（smoke 传 1500/1500/960/540，按 1/4 网格缩放），SOF 回填 16.4 ms。这是板上当前可运行口径
  （EIS 标定仍不完整，见票 24）。
- **EIS 启用元数据（lookahead=0，1536×864 稳定几何）**：60 s 并发运行（`--eis-meta 1 --width 1536 --height 864
  --fx 1200 --fy 1200 --cx 768 --cy 432 --sof-offset-ms 18.3`）：1800 源帧 / 600 发布帧，seg/depth 600/600，
  0 超时/丢帧；`publish_ms` p50/p95/p99/max = 88.767 / **90.974** / 92.843 / 97.417 ms（p95 ≤100）；stage 分阶段
  seg 1.858 / depth 4.583 / plane 0.356 / target 0.193 / codec 0.325 ms p95；encode 1800/1800、p95 3.43 ms；
  消息 max 45634 B。**边界**：此运行只注入有效 `k_stab`/EIS 元数据并计入了票 02 实测 warp p50（1.91 ms），
  没有真正执行 GPU EIS warp（板端 EIS 标定未完成；实际启用态 warp 复测归票 24）。真实启用后需按票 24 复测。
- **joiner CPU 位置对照**（1080p、10 s、EIS bypass 几何、`--encode-mode off`、无 SOF 回填、clean board）：
  - 票 19 默认 `worker=4,5,6,7 / control=0,1,2,3`（joiner A55）：stage system p95 64.134 ms，
    processor 分阶段 seg 7.563 / depth 17.875 ms，`publish_ms` p95 **95.588 ms**（未含 DQ 回填；含 16.4 ms 会 >100）。
  - `worker=4,5,6,7 / control=5`（joiner A76 核 5）：system p95 66.732 ms，seg 1.858 / depth 5.963 ms，
    `publish_ms` p95 **76.516 ms**（含 16.4 ms 回填后 ≈92.9 ms）。
  - `worker=4,6,7 / control=5`（4 worker 共享 3 个 A76 核）：system p95 75.303 ms，publish p95 85.055 ms（较差）。
  - 结论：保留 workers 4/5/6/7，仅把 control（dispatcher/joiner）放到 A76 核 5；AV 节点默认值同步为
    `perception_worker_cpus=4,5,6,7`、`perception_control_cpus=5`。

## 5. 离线正确性/残差记录（链接）

- 生产后处理 `perception_postprocess.cpp` 对票 05 fixture/NumPy 参考：**45 帧 0 mismatch**，最大绝对差 <5e-8；
  位置误差 p50 0.327 m / p90 1.144 m / max 1.847 m，速度误差 p50 0.041 / p90 0.243 m/s，平面 d0 最大误差 2.07 mm；
  记录 `tools/perception/results/ticket20_production_check.json`（复现见 `tools/perception/README.md`）。
- 补偿阈值/衰减/停止预测/门控（2 px/8 px、0.2 m、300 ms TTL、τ=0.5 s、1.0 s）、低于移动阈值只做 ego 变换且不叠加目标速度、
  无有效速度/过期/遮挡/出视场/截断规则、depth 缺失 seg-only 与恢复重置、消息 ≤64 KB 超限降级与计数：
  `test_perception_processor` 10 项（主机全绿），另有 `test_perception_stage` 16 项与 `test_av_webrtc_loopback` 真实
  libdatachannel `av-perception` latest-only 测试。目标定位不确定度 `pos_sigma_m` 与补偿残差 `pred_residual_sigma_m`
  分开上报；默认 0.5 m 定位 sigma、`uncertainty_model="ticket05-fixture-prior-v1"` 是票 05 合成 fixture 先验，
  不是实车标定值（实车/域模型不确定度归票 25/23 标定后替换）。
- 主机全套：`colcon test --packages-select robot_webrtc` **1177 tests / 0 errors / 0 failures / 202 skipped**
  （含 cpplint/uncrustify/copyright/xmllint 与 47 个 gtest 可执行文件）。

## 6. 边界（如实记录）

- 板上无 V4L2 相机（`/dev/video-dec0`/`video-enc0` 是 4 字节普通文件，设备树相机 disabled）；本文件所有测量均为
  30 fps 合成 NV12 源，"SOF" 为合成采集时间戳并按实测 DQ/EIS warp 回填，不是实际 V4L2 SOF→DQ/EIS→感知链路。
  真实相机整链仍待在相机恢复后按票 21/23/24 复测。
- EIS 启用态的真实 GPU warp 未执行（标定未完成），只看 EIS 元数据/`k_stab` 路径与 1536×864 几何；真实启用态归票 24。
- 板端功能链路只验证了 1 个动态目标（COCO 1080p 重采样帧），且该目标全程静止（`predicted=0`、`live_draw=0`、
  `comp_mode=ego`）；移动目标速度/预测、遮挡/丢失/出视场、超限降级等由离线 fixture 与单测覆盖，未在真实道路/机器人
  场景验收；后处理精度敏感度不在本票范围（规格明确排除）。
- 视频并发是同一进程内的 MPP 1080p30 4 Mbps 编码（无 WebRTC 发送/浏览器/网络）；WebRTC/Web 显示延迟不计入本票门槛。
- 测量前清理了板上残留的其它测试进程（Chromium/AV/Data fake env）；10 分钟长跑期间板上无其它 NPU/浏览器负载。
- 生成的可视化/诊断数值：`processor_messages_*_dropped=0`；消息降级顺序与计数只在主机单测（80 目标超 64 KB）验证；
  真实多目标场景下是否会触发降级需在票 25 域模型/真实场景复测。
- 未做/按票 05 基线保留：移动阈值全局 1.389 m/s（未做类别标定/迟滞）、RANSAC 失败无安装高度先验回退（平面无效）、
  无 ROS 2 调试话题（`vision_msgs/Detection3DArray` 非本票硬验收）、无 2D 框 track 级遮挡标注以外的遮挡推理；
  这些需实车/域数据或后续票处理，不作为本票 `av-perception` 显示数据与 10 Hz 发布门槛的豁免。
