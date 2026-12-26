# 票 19 消融与选型报告：AV 感知调度与双模型 RKNN 推理

日期：2026-12-24。分支/工作树：`ticket-19-av-perception`（基于 `main` 4d92f63）。
本报告汇总票 19 目前的业务实现、模型/输入/量化矩阵、调度与 CPU 后处理测量、剪枝+蒸馏候选轨准备度与系统验证缺口；**唯一硬门槛是采集 SOF→`av-perception` 发布 p95 ≤100 ms**，当前仍未证明满足，票不关闭。
详细子报告：`wp0_bench.md`（测量底座/C++ seg 解码/pool+post）、`seg_matrix.md`、`depth_matrix.md`、`wp5_gpu_readiness.md`、`perception_stage_smoke.md`、`seg_postprocess_opt.md`、`prod_path_gate.md`；原始 JSON 在 `results/raw/ablation/`。

## 0. 结论摘要

1. **业务链路已落地并跑通板端真实后端**（commit `922130c`、`7de3417`）：`av/perception/PerceptionStage` 实现非阻塞 EIS consumer → 有界 inbox → stride dispatcher → AI 自有帧环（NV12 拷贝隔离媒体 lease）→ seg/depth 独立 WorkerPool（每 worker 独立 RKNN context、独立 IO mem、RGA 直写输入 mem）→ 同帧 join（超时/迟到/TTL/单模型失败）→ 结果 sink；10→5 Hz→关深度→停 AI 降级梯级；RGA 并发上限；`perception.*` 诊断；AV 节点参数接入。新增 25 个单测，全套 `colcon test --packages-select robot_webrtc` **827 tests / 0 failures**（144 skipped，与改前一致）。
2. **当前最佳精度达标候选**：**seg = YOLO26n-seg 640 letterbox FP16**（mask AP50 **57.07**，门槛 ≥56.07；单 context p50/p95 **59.30/64.79 ms**）、**depth = YOLO26n-depth INT8 640×480 rect（NYU32 校准）**（4:3 δ1 **0.7848** / AbsRel **15.91%**；16:9 裁剪拉伸模拟 δ1 **0.8035** / AbsRel **14.71%**，单 context p50/p95 **39.35/39.64 ms**，SHA `5b12e541…`）。
3. **阶段级实测（真实 RKNN/RGA，10 Hz、30 fps 源、stage 不含采集 DQ/EIS 与 CPU 后处理）**：cache-sync 修复后（commit `1be2529`）2+2 AUTO `system_ms` p50/p95 = **62.7 / 64.3 ms**，1+1 分核（seg core2 / depth core0）**62.9 / 64.1 ms**；修复前为 62.9 / 76.1 ms 与 64.7 / 66.2 ms。60/60 帧全部完成、0 丢帧/超时/过期。
4. **CPU 后处理已优化，gate 仍在边缘**：WP0 `pool+post` 参考解码 p95 **105.5 ms**（seg post 44.1 ms）；优化后 seg post（Model mask、4 线程 A76、SIMD、可分离双线性）p50/p95 **2.88 / 2.99 ms**，接入 pool 后 A76 taskset 复测 e2e p50/p95 **62.3 / 64.0 ms**（2+2 AUTO）与 **64.4 / 64.9 ms**（1+1 分核）；未绑核轮次曾出现 63.2/105.3（2+2）与 60.2/77.6（1+1）尾部。按 stage 64 ms + 采集 DQ 16.4 + EIS 2.3 + post 4.6 + 3D/跟踪/发布 ~5 ms 粗估 **system 典型 ~93–96 ms**，无余量、尾部可能越界，仍未在完整系统上实测；worker 必须绑 A76（落 A55 时 stage p95 108 ms）。
5. **纯 PTQ INT8 seg 全线精度不达标**：n 47.26 / s 52.63 / m 53.14 mask AP50（门槛同规模 FP16 −1 点）；校准域/数量、512/480、输出量化模拟均不能挽救；掉点来自内部激活/权重量化。seg 若要 INT8 需 hybrid（敏感内部层）/QAT/重训，或保留 FP16。one2one FP16 head mask AP50 **57.67**、single p95 59.99 ms，精度略高、延迟略低，可作 head 候选（INT8 未做）。
6. **depth 其它分支**：n-depth INT8 768 精度 0.7729（不过）、p95 72.2 ms（>70 上限）；16:9 近似 rect（736×416/768×448/640×352）精度 0.759–0.761 不过；s-depth INT8 768 过精度但 93.6 ms；m-depth INT8 rect 精度全过但 p95 83–132 ms；nearest Resize 省 ~9 ms 但无精度收益；hybrid 仅做敏感层分析未构建。**640×480 rect 是当前唯一同时过精度与模型段预算的 depth 配置**。
7. **剪枝+蒸馏候选轨**：GPU 服务器 readiness + smoke 完成（环境、数据同步、Torch-Pruning 保守剪枝：n-seg −9.9% 参数 / n-depth −9.5% 参数，输出契约不变；teacher m-seg→student n-seg 与→剪枝 student 的蒸馏可反传，峰值 1.28 GB、~0.5–0.7 s/step）。完整 DepGraph 在 YOLO26 C3k2/C2PSA attention root 上不可用；COCO train2017 与机器人域帧缺失，GPU 被占满；未做板端精度/延迟/RKNN 导出。
8. **生产路径契约/精度门（`prod_path_gate.md`）**：depth 生产路径（RGA stretch → 零拷贝 → native INT8）654/654 帧 **PASS**（median δ1 **0.79839**、AbsRel **14.841%**，与同 NV12 cv2 参考仅差 −0.005 / +0.145pp；修复后重跑指标逐位相同）。seg 生产路径单帧与标准 API 逐 bit 一致，高置信 30 图 ≥0.25 匹配 158/169（93.5%）、mask IoU 0.962；发现并修复**生产 cache-sync 缺陷**（RGA 写 input mem 后缺 `rknn_mem_sync`，导致第 2 帧起输出间歇性错误；commit `1be2529`，修复后 core0/core7 各 15/15 逐 bit 干净）。**已补 300 图 COCO AP**：16:9 拉伸协议生产 RGA mask AP50 **50.46** vs 同 NV12 cv2 参考 **50.84**（Δ −0.38）；**16:9 中心裁剪模拟（无拉伸、保持物体像素尺度、裁剪 GT 1983 标注）生产 RGA mask AP50 54.04 vs cv2 55.58（Δ −1.54）**，bbox AP50 57.26 vs 58.13。RGA 预处理损失在裁剪协议下增大到 1.54；**两种 16:9 模拟下（至少裁剪协议的 cv2/生产）均低于 56.07 门槛**，而 4:3 letterbox 协议为 57.07。说明输入几何（16:9 帧内区 640×360）对精度影响显著，**不能确认 seg 在真实 16:9 部署帧上满足 ≥56.07**；真实机器人 16:9 帧仍未采集/未标注，是 seg 侧最大剩余精度风险。**缓解实测**：16:9→4:3 中心裁剪后再 letterbox（内区 640×480，丢左右各 12.5% 视场）→ 生产 RGA mask AP50 **55.50** / cv2 **56.80**（裁剪 GT 1781 标注），同 GT bbox AP50 比 16:9 直接 letterbox 高 **+3.0**（生产 56.17→59.28）；是否采用需 owner 决定。
9. **未完成/阻塞**：捕获 DQ+EIS 与真实 `av-perception` 发布联调（票 20）、完整 system 的 10 分钟稳定性与视频并发（stage 级 10 分钟已测：6000 帧 0 丢帧，A76 绑核、无其它 NPU 进程时 2+2 p95 64.7 / 1+1 64.3 ms）、AI 满载视频丢帧<1%/编码 p95 +5 ms、EIS 旁路/启用、top-3 系统验证、leave-one-out 归因、30 Hz 探索、500/1000 COCO、真实机器人 16:9 帧、L3 截断、hybrid/QAT/YOLOv8/11 对照、剪枝蒸馏训练与板端评测。**没有任何配置在完整 system 口径下证明过 100 ms 门槛**；按票 19 §7，票保持 blocked/未关闭，不降低验收。

## 1. 测量口径与硬门槛

- `single`：单次零拷贝 `rknn_run`（预处理已在内存，无队列）；100 runs、warmup 10；报告 p50/p95/p99/max。
- `pool`：提交→两模型都完成（含排队/输入写 mem；不含 RGA/CPU 后处理）。
- `pool+post`：在 pool 基础上加 CPU 后处理（worker 内），用于选型。
- `system`：采集 SOF→`av-perception` 发布（含采集 DQ、EIS、RGA、模型、后处理、join、跟踪/3D/补偿、发布）；唯一硬门槛 **p95 ≤100 ms**；模型并行段 `max(T_seg,T_dep)` p95 60–65 ms（上限 70 ms）仅为诊断目标。
- 精度：seg COCO val2017 300 图子集 mask AP50（同规模 FP16 −1 点，n 基线 57.07→≥56.07）；depth NYU Depth V2 Eigen val 654 图单尺度中位对齐 δ1≥0.78、AbsRel≤16%；内存 AI 推理峰值 RSS 增量 ≤256 MB；稳定性 10 分钟。
- 所有板端数字在共享板 `flock /tmp/t19_npu.lock` 下测得，温度 47–56 °C；p99 仅 75–150 帧样本，长跑 p99 未测；部分运行受其他子任务排队影响（已注明）。

## 2. 业务实现（已完成部分）

- 代码：`app/src/robot_webrtc/include/robot_webrtc/av/perception/` 与 `src/av/perception/`（`perception_stage`、`model_executor`、`model_output`、`frame_ring`、`degradation_ladder`、`perception_diagnostics`、`rknn_model`）；`av_node.cpp` 接线；`CMakeLists.txt` RKNN/RGA 可选链接；采集池默认 8、EIS 输出池默认 6（上限 16）。
- 测试：`test_frame_ring`（4）、`test_degradation_ladder`（6）、`test_perception_stage`（11）共 25 个；覆盖同帧 strided join、window 满丢最新、depth 失败 seg-only、seg 失败仍 join、join 超时+迟到丢弃、TTL、RGA 并发上限、降级梯级完整路径与恢复、慢 worker 不持有媒体池 lease、stop/restart、诊断、核心掩码、letterbox 变换。
- 诊断：`perception.*` 键（strides/drops/timeouts/stale/worker errors、`model_max_ms_*`、`join_ms_*`、`system_ms_*`、seg/depth RGA prepare 与 run 分位、degrade 状态）。
- 板端发现并修复：(1) `rknn_dup_context` + 零拷贝 native 输出不写 dup context 输出（WP0 §10.1）→ `dup_context` 默认 false；(2) librga 2.2.0 对 dma-buf fd + RGB888 `imfill` 返回 EINVAL → letterbox 灰边改为源几何变化时 CPU 预填输入 mem + `rknn_mem_sync(TO_DEVICE)`，RGA 只写内矩形。
- 板端冒烟：见 `perception_stage_smoke.md`（n-seg FP16 + n-depth INT8 640×480：修复后 2+2 p95 **64.3 ms**、1+1 **64.1 ms**、1+2 73.5 ms；FP16 基线 173.8 ms；n INT8 768 组合 107.0 ms）。
- 生产路径缺陷修复（commit `1be2529`）：`rknn_model.cpp::prepareInput()` 在 RGA `improcess` 后补 `rknn_mem_sync(BIDIRECTIONAL)`、`run()` 读 output 前补 `rknn_mem_sync(FROM_DEVICE)`；修复后 seg 多帧 core0/core7 各 15/15 逐 bit 干净，depth 654 gate 与 smoke 复测通过（`prod_path_gate.md` §3.5）。
- **CPU 亲和性（2026-12-25）**：RKNN 在 `rknn_run()` 内执行 CPU 算子（n-depth 640×480 有 3 个 CPU Resize；seg 也有 CPU 阶段）与输出拷贝，都跑在 worker 线程上。整进程 taskset 对照：A76（4-7）2+2 system p95 **65.2 ms**（seg run 60.6、depth 40.1），A55（0-3）**108.1 ms**（seg run 100.1、depth 69.8）；单 context 在任何 NPU 核上 depth 都 ~39.5 ms。未绑定时 worker 随内核落 A55/A76，同一配置会在 39/69 ms 两档间跳（f3/f4/f5/f6 vs f2/f3b）。已改 `av_node.cpp`：AV 节点默认 `worker_cpus={4,5,6,7}`（A76）、`control_cpus={0,1,2,3}`（A55，dispatcher/joiner 轻量）；per-thread 绑定实测 8 s 2+2 p50/p95 62.0/63.0、1+1 63.6/64.3 ms，10 分钟 6000 帧 p95 **64.7 ms（2+2）/ 64.3 ms（1+1）**、0 丢帧/超时/过期、degrade 0（另有 f9 在空闲 AV 节点占用 4 个 context 时 2+2 p95 68.6 ms）。详见 `perception_stage_smoke.md` §6；票 20 的 CPU 后处理也必须放 A76。

## 3. 模型矩阵（摘要）

### 3.1 seg（`seg_matrix.md`）

| 配置 | mask AP50 | mask AP | bbox AP50 | single p50/p95 (ms) | RSS | 精度门槛 | 结论 |
|---|---:|---:|---:|---|---:|---|---|
| n-seg 640 FP16 基线 | **57.07** | 36.77 | 60.06 | 59.30 / 64.79 | 62.8 MB | 基线/过 | 当前 seg 交付候选 |
| n-seg 640 纯 PTQ INT8（COCO128 校准，4 输出 split head） | 47.26 | 29.36 | 48.41 | 31.36 / 31.41 | 38.5 MB | 不过（−8.81） | 淘汰：精度崩，延迟有余 |
| s-seg 640 FP16 | 65.28 | 43.26 | 68.48 | 108.95 / 114.47 | — | — | 精度高、太慢 |
| s-seg 640 INT8 | 52.63 | 32.31 | 52.28 | 57.88 / 62.28 | — | 不过（−11.65） | 淘汰 |
| m-seg 640 FP16 | 69.77 | 46.27 | 73.09 | 301.01 / 337.01 | — | — | 非实时 |
| m-seg 640 INT8 | 53.14 | 31.26 | 54.41 | 125.59 / 125.88 | — | 不过（−15.63） | 淘汰 |
| n-seg 512 INT8（512 letterbox） | 51.43 | 31.78 | 53.40 | 21.65 / 23.17 | — | 低于 56.07；512 FP16 未测 | 淘汰 |
| n-seg 480 INT8（480 letterbox） | 48.15 | 30.36 | 50.18 | 18.94 / 20.64 | — | 低于 56.07；480 FP16 未测 | 淘汰 |
| n-seg 640 one2one FP16（topK 无 NMS） | **57.67** | 36.95 | 60.48 | 59.77 / 59.99 | — | 过 | head 候选；INT8 未做 |

- n-seg INT8 校准对照：COCO128 47.26、COCO32 48.09、NYU128 47.79、BGR-swap 47.11；输出量化模拟（框 2.8 px/分数 0.00385）仍 56.97（−0.10）→ 主要掉点来自内部激活/权重量化。不拆输出时 `[1,116,8400]` 共享 int8 scale 会把 scores 压成 0，故拆分 `boxes/scores/coeffs + proto` 四输出；本仓库生产后处理尚未接 split head（`seg_decode` 只支持两输出 L1）。
- 未做：500/1000/full COCO、512/480 FP16 基线、one2one INT8、L2/L3 + `tail.onnx`/ORT、hybrid/QAT、YOLOv8n-seg/YOLO11n-seg 对照、机器人域标注精度。

### 3.2 depth（`depth_matrix.md`）

| 配置 | 精度/校准 | 输入 W×H | δ1 | AbsRel | p50/p95 (ms) | RSS峰值Δ | 精度门槛 | 模型段 | 结论 |
|---|---|---|---:|---:|---|---:|---|---|---|
| n-depth FP16（基线） | FP16 | 768×768 stretch | 0.7813 | 15.72% | 133.80 / 134.15 | 44.1 MB | 过 | 不过 | 基线 |
| n-depth INT8 | NYU32 | 768×768 stretch | 0.7729 | 16.15% | 71.99 / 72.22 | 23.5 MB | 不过（差 0.0071/0.15pp） | 不过（>70） | 淘汰（coco8 4 图 0.7807 刚好过线但脆弱） |
| **n-depth INT8** | **NYU32** | **640×480 rect** | **0.7848**（16:9 模拟 **0.8035**） | **15.91%**（16:9 模拟 14.71%） | **39.35 / 39.64** | 16.4 MB | **过** | **过** | **当前 depth 交付候选**（SHA 5b12e541…） |
| n-depth FP16 | — | 640×480 rect | 0.7830 | 15.99% | 70.53 / 70.67 | 28.1 MB | 过 | 边缘（≈70） | 备选 |
| n-depth INT8 | NYU32 | 736×416 rect | 0.7607 | 16.82% | 39.51 / 39.71 | 16.8 MB | 不过 | 过 | 16:9 近似 rect 精度不行 |
| n-depth INT8 | NYU32 | 768×448 rect | 0.7589 | 16.75% | 42.40 / 43.94 | 17.8 MB | 不过 | 过 | 同上 |
| n-depth INT8 | NYU32 | 640×352 rect | 0.7556 | 16.95% | 30.03 / 30.25 | — | 不过 | 过 | 同上 |
| n-depth INT8 nearestall | NYU32 | 768×768，3×nearest | 0.7664 | 16.51% | 62.80 / 67.42 | 20.8 MB | 不过 | p95 在 70 内 | 省 ~9 ms，精度掉更多 |
| n-depth INT8 nearestfeat | NYU32 | 768×768，2×nearest | 0.7707 | 16.29% | 74.79 / 78.15（A/B 波动 58–72） | 20.8 MB | 不过 | 不稳定 | 无精度收益 |
| s-depth INT8 | NYU32 | 768×768 stretch | 0.7865 | 15.35% | 93.38 / 93.55 | 29.7 MB | 过 | 不过 | 淘汰（太慢） |
| s-depth INT8 | NYU32 | 736×416 / 640×384 rect | 0.7626 / 0.7670 | 16.58% / 16.40% | 49.9 / 50.1；37.7 / 56.7 | — | 不过 | 过 | 淘汰 |
| m-depth INT8 | NYU32 | 768×768 stretch | 0.8377 | 13.03% | 158.13 / 158.21 | 46.5 MB | 过 | 不过 | 高精度非实时 |
| m-depth INT8 | NYU32 | 736×416 / 768×448 / 640×352 / 640×384 rect | 0.8082 / 0.8107 / 0.7874 / 0.8015 | 14.35% / 14.19% / 15.29% / 14.67% | 119.7/131.6；89.9/92.7；83.1/84.7；91.8/92.1 | 28.8–35.0 MB | 全过 | 全不过（p95>70） | 精度过、延迟不达 |
| m-depth FP16（既有） | — | 768×768 | 0.8386 | 12.81% | 358.4 / 392.8（AUTO 30） | 151.2 MB | 过 | 不过 | 非实时 |

- 16:9 模拟协议：NYU 640×480 中心裁剪 640×360 → stretch 到模型输入 → 输出逆变换回 640×360 → 与裁剪 GT 同 DepthMetrics 比较；n INT8 640×480 0.8035/14.71%、n FP16 640×480 0.8102/14.42%、n FP16 768 参考 0.8046/14.63%。
- 校准域：n-depth INT8 768 对校准集敏感（δ1 0.7685–0.7807，差 0.012）；票面旧数字 0.744/0.797–0.800 未复现；必须固定协议、校准/评测分离。
- hybrid：仅对 n-depth 做 `accuracy_analysis`（最敏感 `/model.10/m/m.0/attn/MatMul_1_output_0_mm`，SDPA Q·Kᵀ，cos 0.9784/SQNR 12.1 dB），未构建 hybrid 模型（768 已超延迟、640×480 已过、成本高）。QAT 未做。

### 3.3 输入/head/CPU 后处理

- seg 512/480 已测 INT8（精度不过）；512/480 FP16 未测。depth rect 全矩阵见上；Resize nearest 可行但仅延迟、无精度收益（nearestall INT8 768 67.42 ms，δ1 0.7664）。
- head：one2one FP16 57.67 AP50（+0.60）/ p95 59.99 ms（−4.8 ms）；one2many L1 是默认候选；L2 split-head INT8 已出模型但仅用于 seg 精度矩阵（生产解码/发布归票 20）；L3 未做。
- C++ seg 解码参考（`seg_decode.*`）：合成 fixture 297/297 框一致、mask 0 像素差；24 张真实板端输出 4704/4746 匹配（max box 1.4e-14、score 5e-10、mask 0 像素差），未匹配全为 NMS 分数并列时 numpy 非稳定排序差异；native NHWC 与标准 API 等价。

## 4. 调度与 CPU 后处理（`wp0_bench.md`）

- **当前候选 n-seg FP16 + n-depth INT8 640×480，2+2 AUTO window4 10 Hz，含 C++ seg 参考后处理**：`model_max/e2e p95 = 105.4/105.5 ms`，0 丢帧，RSS 增量 134.2 MiB，NPU max 52.7 °C；seg post p50/p95 44.1/44.5 ms，depth post 4.6/20.6 ms；post none 时 e2e p95 75.0 ms。
- **1+1 分核 / 1+2 当前参考后处理下 10 Hz 不可用**：单 seg context run+post ≈102–103 ms；1+1 post both e2e p95 388.9 ms（post none 89.0 ms）；1+2 post both p95 291.6 ms。**瓶颈是 seg 后处理**。
- seg post 成本：NYU 1536×864 大框（99 框/帧、7.95M mask 像素）44.4 ms p50；COCO139 300 小框（0.86M mask 像素）15.0/37.9 ms；成本由 mask 总面积主导，远高于票面 3–5 ms 预留。
- `CORE_0_1_2` 多 context 全 mask7 严重退化（2+2 core7 p95 549 ms、丢 25/100；3+3 core7 615 ms、丢 26/100）；单模型 core7 正常（seg 59.5/60.5、depth 131.9/163.0）；3+3 AUTO p95 164.3 ms、RSS ~246 MiB。多 context 继续用 AUTO/按模型分核。
- batch 1/2/3（N context 每波 N 帧，附录）：seg 16.82 / 31.45 / 41.14 fps，RSS 53.3/81.1/108.6 MiB。
- **dup_context**：rknn_dup_context + zero-copy native 输出不写 dup context 输出（标准 API 正常）；生产默认 false。
- 板端阶段级候选布局（不含后处理）：2+2 p95 76.1 ms、1+1 66.2 ms、1+2 73.5 ms、RGA 串行 77.4 ms（见 `perception_stage_smoke.md`）。

## 5. 剪枝 + 蒸馏候选轨（`wp5_gpu_readiness.md`）

- 环境：lab `ai3090` 独立 venv（torch 2.4.0+cu121、ultralytics 8.4.250、torch-pruning 1.6.1）；权重已同步；数据已同步 coco16/coco300/nyu_train795；**COCO train2017 与机器人域帧缺失**、4×RTX 3090 被他人占满（只选最空卡跑 2-iter 短实验，峰值 1278 MB）。
- 结构剪枝：Torch-Pruning DepGraph 在 YOLO26 C3k2/C2PSA attention root 卡死，完整 Backbone/Neck 不可用；保守方案只剪 plain Conv + SPPF 7 层（输出契约保持）：n-seg −9.945% 参数（2.815M，ratio 0.25）、n-depth −9.462% 参数（5.754M，ratio 0.50），forward finite；checkpoint 在 `/hd_2t/lj/t19/logs/`。
- 蒸馏 smoke（2 iters，batch2，coco16，640）：m-seg→n-seg total loss 21.09（task 17.54/ feat 1.079/ out 30.13）、0.493 s/step、grad_norm 273；m-seg→剪枝 student 20.31、0.695 s/step、grad_norm 315；均 backward OK。未做板端精度/延迟/量化。
- 下一步：补 COCO train2017 与机器人域数据、解决 DepGraph 对 YOLO26 的依赖（或改 YAML width-scaled student + 权重迁移）、扩 10/20/30% 档训练→RKNN INT8→板端评测。按票为必做候选但不阻塞关闭。

## 6. 系统验证现状与缺口（Phase 4 / §2）

已验证：10 Hz 节拍（stride=3，30 fps 源，6 s 冒烟 60/60 帧）；RSS 增量 134.2 MiB（候选 2+2 pool+post，≤256 MB；优化后 2+2 ~140 MiB）；NPU 温度 41–56 °C；0 丢帧/超时/过期（短时、无相机/无编码/无 WebRTC 并发）；生产路径 depth 654 帧精度门 PASS、seg 多帧逐 bit 一致与高置信一致（`prod_path_gate.md`）；优化 seg 后处理 2.9 ms、pool+post e2e p50/p95 59.7/64.0 ms（2+2，干净轮次）；板端 `robot_webrtc_av` 以 `capture_enabled=false perception_enabled=true` 构建并启动成功（4 个 RKNN context，日志 `rknn=found rga=found`，无帧流）。

未验证/未完成：
- **完整 system p95 ≤100 ms**（`av-perception` 发布联调、采集 DQ + EIS warp + 后处理 + 3D/跟踪/补偿/发布一体；票 20/21）；按典型值粗估 ~93–96 ms、无余量；绑 A76 后 10 分钟 stage 长跑 p95 68.6/64.5 ms，但不等于 system 联合 p95；
- **真实 16:9 帧/机器人域 seg AP**：16:9 拉伸协议生产 RGA mask AP50 50.46（cv2 50.84）；16:9 中心裁剪模拟生产 RGA 54.04（cv2 55.58），均低于 56.07 门槛；4:3 中心裁剪缓解方案生产 RGA 55.50 / cv2 56.80（丢 25% 水平视场，同 GT bbox +3.0）；4:3 letterbox 协议 57.07 不能直接外推到 16:9 帧；真实机器人 16:9 帧未采集/未标注；板端相机 `/dev/video11` 缺失，真实采集链路未联调；
- ~~10 分钟稳定性~~ → **stage 级已测**（绑 A76、10 Hz、30 fps 合成源、600 s、6000/6000 帧、0 丢帧/超时/过期、degrade 0；2+2 p50/p95/p99 63.1/64.7/69.5 ms、1+1 63.4/64.3/64.7 ms，`perception_stage_smoke.md` §6）；**完整 system 10 分钟、RSS/温度/频率长跑、p99 长跑（含视频并发）未做**；
- AI 满载下视频丢帧 <1%、编码 p95 增量 ≤5 ms、WebRTC 并发；
- EIS 旁路/启用（lookahead=0；标定缺失）、RGA 串行/并行对视频 p95 的影响；MPP 单 context 复测；
- top-3 系统验证、Phase 2 关键交互、Phase 3 组合 + leave-one-out、30 Hz 吞吐附录；
- 真实机器人 16:9 帧深度精度/延迟（以 16:9 模拟代替）、500/1000 COCO、机器人域标注精度。

## 7. 选型与淘汰原因

| 候选 | 精度 | 延迟/内存 | 结论/淘汰原因 |
|---|---|---|---|
| n-seg FP16 640（one2many L1） | 4:3 协议过（57.07）；16:9 拉伸协议生产 RGA 50.46（cv2 50.84）；16:9 裁剪模拟 54.04（cv2 55.58，**低于 56.07**） | single p95 64.8 ms；2+2 阶段 seg p95 61 ms | **保留：seg 交付候选**；RGA 预处理损失 0.4–1.5 AP50，但 16:9 部署帧精度未过门槛，需 4:3 裁剪/16:9 重训或真实帧验证；FP16 内存 2 context 未超 256 MB 组合预算 |
| n-seg FP16 640 one2one | 过（57.67） | single p95 60.0 ms | head 候选；收益有限，INT8 未做 |
| n-seg 纯 PTQ INT8（640/512/480） | 不过（最大 51.43） | 21–31 ms | 淘汰：精度崩（内部量化） |
| s/m-seg INT8 | 不过（52.6/53.1） | 57.9/125.6 ms | 淘汰 |
| n-depth INT8 640×480 rect | 过（0.7848；16:9 模拟 0.8035） | single p95 39.6 ms | **保留：depth 交付候选**（需真实 16:9 帧复核） |
| n-depth INT8 768 stretch | 不过（0.7729） | p95 72.2 ms | 淘汰：精度差 0.007 且 >70 ms |
| n-depth 16:9 近似 rect（736×416/768×448/640×352） | 不过（0.756–0.761） | 30–44 ms | 淘汰：精度 |
| n-depth INT8 nearestall/nearestfeat 768 | 不过（0.766/0.771） | 67.4/78 ms | 淘汰：精度且无收益 |
| s-depth INT8 768 / rect | 768 过 0.7865；rect 不过 | 93.6 / 50 ms | 淘汰：慢或精度 |
| m-depth INT8 rect | 过（0.787–0.811） | p95 84.7–131.6 ms | 淘汰：延迟不达模型段预算 |
| m-depth FP16/INT8 768 | 过（0.839/0.838） | 393/158 ms | 淘汰：非实时 |
| seg C++ 参考后处理（WP0） | 与 Python 参考一致 | p50 44 ms（NYU 大框） | 不进交付；已优化：Image bit-exact 7.5 ms、**Model mask 2.9 ms**（4t A76；`seg_postprocess_opt.md`） |
| CORE_0_1_2 全 context mask7 / 3+3 默认 | — | p95 549–615 / 164 ms | 淘汰：多 context 严重退化/内存高 |

## 8. 建议的下一步（按优先级）

1. 票 20：落地 `av-perception` 发布与融合（seg 解码接已优化的 `SegDecoder`，默认 Model mask/4t A76/SIMD；发布 model-space mask + mask_rect 或混合策略），并把 3D/ByteTrack/发布一并计入 system p95。
2. 在真实 AV 节点上跑候选组合（n-seg FP16 640 + n-depth INT8 640×480 rect，2+2 或 1+1）做 10 Hz 系统 p95、10 分钟稳定、视频/编码并发验证（票 20/21/24）；补跑真实 RGA 输入的 seg COCO AP；恢复相机后做真实采集/EIS 联调。
3. 机器人 16:9 真实帧采集与无标注 teacher agreement；若 640×480 rect 在真实帧不成立，则 depth 无 10Hz 可选配置，需要剪枝/蒸馏/更激进量化或回 spec 讨论预算。
4. 剪枝+蒸馏轨：补 COCO train2017/机器人域数据，解决 DepGraph C3k2 依赖或 width-scaled student，训练后 RKNN INT8 板端评测；QAT 仅条件允许时。
5. 视余量做：seg one2one INT8、L3 可行性、YOLOv8/11 对照、30 Hz 探索（不设门槛）。

## 9. 文件索引

- 业务代码：`app/src/robot_webrtc/{include,src}/robot_webrtc/av/perception/`；`av_node.cpp`；测试 `test/unit/av/test_{frame_ring,degradation_ladder,perception_stage}.cpp`。
- 工具/脚本：`tools/npu/yolo26/{bench_rknn.cpp,seg_decode.*,seg_decode_test.cpp,seg_decode_check.py,depth_matrix_*.py,depth_matrix_rss.cpp,seg_matrix_*.py,seg_matrix_*.sh,perception_board_smoke.cpp,perception_board_*.sh}`；训练轨 `tools/npu/yolo26/train/`。
- 结果：`tools/npu/yolo26/results/ablation_report.md`（本文件）、`results/ablation/{wp0_bench,seg_matrix,depth_matrix,wp5_gpu_readiness,perception_stage_smoke,seg_postprocess_opt,prod_path_gate}.md`、`results/roofline/`（finalist Roofline/预算，2026-12-25）、`results/raw/ablation/{wp0,seg_matrix,depth_matrix,wp5_gpu_readiness,perception_smoke,prod_gate}/`；模型 SHA 见各子报告与 `manifests/`。
- 板端模型不入库：`/home/cat/work/npu-bench/{models,t19-seg/models,t19-depth/models}`；x86 转换目录 `/home/yang/rknn232/t19-*`；GPU 服务器 `/hd_2t/lj/t19`。

## 10. 代码评审后续（2026-12-24）

已修：
- **join 超时与 TTL 冲突**：`join_deadline = min(submit + join_timeout, capture + result_ttl − min(20 ms, ttl/5))`，深度停顿时会在 TTL 前以 seg-only 发布并在之后丢弃迟到结果；`test_perception_stage` 新增 `JoinTimeoutIsCappedByTtlSoSegOnlyStillPublishes` 并替换了旧 TTL 用例。
- **RawTensor 输出 stride**：增加 `w_stride/h_stride/size_with_stride`（由 `rknn_model.cpp` 从 native attr 填充），票 20 解码可按实际 layout/stride 处理。
- **参数校验/默认值**：`perception_*_input_mode` 非法值告警回退；`perception_letterbox_value` 走范围校验；CPU 列表解析移入 `parse_cpu_list/format_cpu_list` 并严格校验整串；`perception_worker_cpus/control_cpus` 默认值由 `PerceptionStageConfig` 格式化而来；`set_result_sink` 在 `start()` 前调用；删除 `ModelSpec::model_name` 未使用字段。
- 清理过时的候选/debug 脚本（保留 `perception_board_smoke.cpp` 与 `perception_board_candidates.sh`）。

仍未解决/需要后续票处理（评审确认）：
- ~~**生产路径契约/正确性门未闭合**~~ → 已做（`prod_path_gate.md`）：depth 654 帧生产路径 PASS（δ1 0.79839/14.841%）；seg 单帧逐 bit 一致、30 图高置信 93.5%；发现并修复生产 cache-sync 缺陷（`1be2529`，修复后 15/15 干净）。**剩余**：真实 RGA 输入的 COCO GT seg AP 未重跑（当前 AP 为 cv2 口径）。
- **业务范围边界**：ByteTrack、2D/3D 融合、位姿补偿、`av-perception` 发布留给票 20；AV 节点当前 sink 为空（推理结果只做统计、未发布），`system_ms` 只到 join，真实 system p95 未测。
- **矩阵缺口**：seg 512/480 FP16 基线、one2one INT8、L2 生产 decode/L3 可行性、CPU 后处理因子（最大类优先/scratch/多线程/A55&A76/tail ONNX）、finalist 500/1000 COCO、真实机器人 16:9 帧（当前只有 NYU 裁剪拉伸模拟）、s-depth FP16 rect。
- ~~**系统验证缺口**：Roofline/预算图尚未按 finalist 重新生成~~ → 已按 finalist 重算（2026-12-25，`results/roofline/`：seg FP16 640 NPU 48.6 ms、n-depth INT8 640×480 NPU 39.7 ms / 649.7 GOP/s / 32.5% roof；预算图 2+2 92.9 ms、1+1 92.5 ms，A76 绑核 10 min 长跑 stage p95 64.69/64.26 + 实测固定项拼装、非联合 p95）；~~AI 线程默认未绑 A55~~ → 2026-12-25 实测 worker 必须绑 A76（A55 时 stage p95 108 ms），AV 节点默认 `worker_cpus={4,5,6,7}`、`control_cpus={0,1,2,3}`；`perception_worker_cpus/control_cpus` 仍可覆盖；`depth_valid` 目前只表示推理成功（值域/无效深度判断在票 20 后处理）；sink 在 joiner 线程同步执行（票 20 后处理需保持快速或移到独立 worker）；采集/EIS 池默认增大缺视频回归证据。
- **测试**：生产感知测试仍用真实单调时钟 + sleep/waitUntil，未注入确定性时钟；缺少 AV 节点参数/launch 级集成测试（28 个新参数）。

## 11. 后续进展（2026-12-24 晚，评审后）

### 11.1 seg CPU 后处理优化（`seg_postprocess_opt.md`）

- 复测基线（NYU 1536×864、99 框、7.95M mask px/帧、A76 单线程）：**47.52/47.60 ms** p50/p95。拆解：canvas→原图双线性+阈值 29.32 ms（61.8%）、coeff×proto 7.46 ms（15.7%）、proto→canvas 3.82 ms、mask 分配/清零 3.23 ms、80 类分数扫描 3.10 ms；候选/NMS/letterbox 逆变换 ~0.1 ms。
- 优化（`seg_decode` 可切换变体，默认参考行为不变）：scratch 复用、可分离 bit-exact 双线性、SIMD coeff 点积、持久线程池、A76 绑核（core4–7）。

| 变体（4 线程 A76） | NYU p50/p95 | COCO139 p50/p95 | 正确性 | 结论 |
|---|---:|---:|---|---|
| V1 参考 plain（1 线程） | 47.52 / 47.60 ms | 14.61 / 14.67 ms | 与 Python 参考 0 像素差（25 图 47M 像素） | 基线，不进交付 |
| V5 Image（bit-exact） | **7.52 / 7.57 ms** | 3.29 / 3.34 ms | 全 4848 框 mask 0 像素差；与参考 det 一致 | 首选（要求逐像素精确） |
| V3 Model（640 空间 mask） | **2.89 / 4.25 ms** | 2.81 / 3.63 ms | 重建回原图：像素加权 IoU 0.99906，mean 0.9965，min 0.739（极小框），NYU mask 像素 1.40M（17.6%） | **推荐生产默认**（票 20 发布 model-space mask + mask_rect） |
| V2 Proto（160 空间 mask） | 1.88 / 1.91 ms | 2.17 / 2.19 ms | mean IoU 0.912，min 0.286，35% 框 <0.9 | 不推荐（除非票 20 接收 proto logits 再上采样） |

- **A55 不可用**：参考 202 ms、V5 125 ms、V3 29.3 ms、V2 13.1 ms（单线程）；A55 4 线程 V5 仍 35.6 ms。后处理必须绑 A76（core4–7）。
- 关键：4 线程必须用持久线程池（每帧新建线程额外 3–6 ms）；`-march=armv8.2-a+fp16` + `simd=true`。conf 0.25 会把 NYU 存活框降到 0，仅作因子参考。
- **已接入 WP0 pool 实测**（`seg_postprocess_opt.md` §5.1，`--post both --dup 0`）：2+2 AUTO e2e p50/p95 **62.3/64.0 ms**，1+1 分核 **64.4/64.9 ms**（整进程 taskset A76 复测；未绑核轮次 2+2 曾 59.65/64.02 ms、另一轮尾部 63.23/105.26 ms）；seg post p50/p95 2.88/3.05 ms，depth post 4.51/4.53 ms，0 丢帧，RSS 增量 ~140 MiB（2+2）。与参考解码的 pool+post 105.5 ms 相比节省 ~41 ms。
- 未做：one2one C++ 解码成本对比、完整生产 app 中的 CPU 争用/10 min 隔离多轮中位数。

### 11.2 更新后的 100 ms 预算投影（待真实 system 验证）

用 cache-sync 修复、A76 绑核后的阶段级实测（`perception_stage_smoke.md` f10，真 RKNN/RGA，10 Hz，30 fps 合成源，无采集 DQ/EIS）+ 实测 pool+post（`seg_postprocess_opt.md` §5.1）估算：

| 布局 | stage p95（f10，10 min） | pool+post e2e p95（实测，干净轮） | + 采集 DQ 16.4 + EIS 2.3 + 3D 2.4 + 跟踪 ~1 + 发布 ~2（+24.1 ms） | 粗估 system p95 | 判定 |
|---|---:|---:|---:|---:|---|
| 1+1 分核（seg core2 / depth core0） | 64.3 ms | 64.9 ms（A76 绑核复测） | +24.1 | **~89 ms** | 边缘，无余量 |
| 1+1 + Image mask（逐像素精确，post +4.6 ms） | 64.3 ms | ~70 ms（按 post 4.6 估） | +24.1 | **~94 ms** | 边缘 |
| 2+2 AUTO | 64.7 ms | 64.0 ms（A76 绑核复测） | +24.1 | **~89 ms** | 绑 A76 后可行，但尾部与采集/EIS 叠加后无余量 |

- 以上是粗估，**不是实测 system**；仍需票 20 的 `av-perception` 发布/3D/跟踪与真实采集/EIS/相机联调、10 分钟 system 稳定与视频并发验证。
- 结论：seg 后处理优化后不再是 44 ms 阻塞；**CPU 亲和性是硬约束**（worker 落 A55 时 stage p95 108 ms）。绑 A76 后 10 分钟 stage 长跑 p95 64.7（2+2）/ 64.3（1+1）ms、0 丢帧；剩余风险是尾部（长跑 p99 69.5/64.7、max 71.8/67.2 ms）与真实采集/EIS/3D/跟踪/发布开销叠加后无余量。

### 11.2.1 20 Hz 模型侧实测（2026-12-25，`bench_rknn_opt pool`，post both，A76 taskset，1536×864 输入）

| 配置 | 节拍/上限 | 帧 | 丢弃 | e2e p50/p95 | seg run p50 | depth run p50 | RSS after |
|---|---|---:|---:|---:|---:|---:|---:|
| 2+2 AUTO，window 8 | 20 fps 定频 10 s | 200/200 | 0 | **63.6 / 65.7 ms** | 60.2 ms | 41.1 ms | 162 MB |
| 2+2 AUTO，window 8 | `fps 0` 无上限 8 s | 229/229 | 0 | 287.8 / 294.7 ms（排队）→ **27.7 fps** | 68.4 ms | 43.0 ms | 168 MB |
| 3+3 AUTO，window 16 | `fps 0` 无上限 8 s | 267/267 | 0 | 475.9 / 568.6 ms（排队）→ **31.9 fps** | 90.2 ms | 63.3 ms | 236 MB |

- **模型侧 2+2 已能支撑 20 Hz 输出节拍**（20 fps 定频 0 丢帧、e2e p95 65.7 ms）；3+3 吞吐更高（31.9 fps）但 RSS 236 MB 接近 256 MB 门槛且多 context 单帧变慢。
- 这是 **bench pool 口径**（提交→模型+post 完成，无 RGA/join/采集/EIS）；20 Hz **每帧延迟 ≤50 ms** 不成立（固定串行项 ~28 ms，模型+join 需 ≤22 ms，当前 64 ms 级）。20 Hz 低延迟需要模型再快 2.5–3×（INT8/QAT/剪枝蒸馏）并压缩采集 DQ 等固定项。

### 11.3 生产路径契约/精度门与 cache-sync 缺陷（`prod_path_gate.md`）

- **depth 生产路径 PASS**：654/654 NYU 16:9 模拟帧经生产 `RknnModelExecutor`（RGA stretch 1536×864 NV12 → 零拷贝 input mem → native INT8），median δ1 **0.79839**、AbsRel **14.841%**、RMSE 0.55707（门槛 ≥0.78 / ≤16%）；与同 NV12 cv2+标准 API 参考（0.80343 / 14.697%）差 −0.005 / +0.145pp；prepare p50 2.03 ms、run p50/p95 39.16/39.54 ms；无 R/B 通道交换；3 帧生产序列 vs fresh 逐 bit 一致。
- **seg 生产路径**：单帧（每帧新进程）生产输出与“同一张 RGA 预处理图”的标准 API 输出 5/5 fixtures 逐 bit 一致（det/proto exact_frac 1.0），契约/layout/顺序正确；30 图高置信 ≥0.25 匹配 158/169（93.5%，框 mean 1.36 px，mask IoU 0.962）、≥0.5 94/96（97.9%，IoU 0.968）。RGA vs cv2 的 box 回归对插值敏感，低阈值差异大。
- **发现生产 cache-sync 缺陷**：`prepareInput()` 在 RGA `improcess` 写 input mem 后未调用 `rknn_mem_sync`，RKNN 2.3.2 在第 2 帧起间歇读到旧 input cache（core0 8/15、core7 6/10 clean）；`run()` 读 output mem 前也缺 `FROM_DEVICE` sync。**已在 commit `1be2529` 修复**：RGA 后 `BIDIRECTIONAL` sync、读 output 前 `FROM_DEVICE` sync。修复后 core0/core7 各 **15/15 逐 bit 干净**（det/proto exact_frac 1.0）；depth 654 gate 重跑指标逐位相同仍 PASS；smoke 2+2/1+1 均 60/60、p95 64.3/64.1 ms。
- **生产 seg COCO AP（300 图）**：
  - 16:9 **拉伸**协议：生产 RGA mask AP50 **50.46** / AP 31.81 / AP75 34.00，bbox AP50 52.39 / AP 36.66 / AP75 39.29；同 NV12 cv2+标准 API 参考 mask AP50 **50.84** / AP 32.35 / AP75 34.91，bbox AP50 53.15 / AP 37.49 / AP 40.83；Δ −0.38 / −0.54 / −0.91（mask）、−0.76 / −0.83 / −1.54（bbox）。
  - 16:9 **中心裁剪**模拟（保持物体像素尺度、裁剪 GT 1983 标注）：生产 RGA mask AP50 **54.04** / AP 35.26 / AP75 37.82，bbox AP50 57.26 / AP 41.17 / AP 44.08；cv2 参考 mask AP50 **55.58** / AP 35.84 / AP75 38.78，bbox AP50 58.13 / AP 41.60 / AP 44.33；Δ −1.54 / −0.58 / −0.96（mask）、−0.87 / −0.43 / −0.25（bbox）。
  - **解读**：拉伸协议与 4:3 letterbox 的 57.07 差 ~6.6 AP50，来自输入几何（内区 640×360 vs 640×480）；裁剪模拟下生产 RGA 54.04、cv2 55.58，**均低于 56.07 门槛**，RGA 相对 cv2 损失 1.54。4:3 协议的 57.07 不能外推到 16:9 部署帧；真实机器人 16:9 帧仍未采集/标注。
  - **缓解方案实测（16:9→4:3 中心裁剪后 letterbox，内区 640×480，`seg300_crop43_16x9.py`）**：裁剪 GT 1781 标注下生产 RGA mask AP50 **55.50** / AP 36.79 / AP75 40.17，cv2 参考 **56.80** / 37.70 / 41.45（Δ −1.30）；bbox AP50 59.28 / 60.34。同 GT 的 bbox 对照（当前 16:9 letterbox 框映射到裁剪 GT，`seg300_remap_to_crop43.py`）：生产 56.17→**59.28**（+3.11）、cv2 57.35→**60.34**（+2.99）。代价：丢左右各 12.5% 视场（16:9 GT 1983 标注中 ~10% 落入裁剪区外）。是否采用需 owner 决定（可选：16:9 数据重训/校准、增大输入尺寸、或实测真实帧）。
- **剩余风险**：真实 16:9 帧/机器人域 seg AP 未验证（16:9 拉伸协议 50.46 vs 4:3 协议 57.07）；修复后 depth 多帧 vs 单帧逐 bit 抽检未重跑；真实相机 `/dev/video11` 在板端缺失，完整 AV 节点采集/EIS 联调未做。
