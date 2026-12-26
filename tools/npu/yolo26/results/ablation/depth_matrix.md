# YOLO26 n/s/m-depth 矩阵：FP16 / 纯 PTQ INT8、rect 输入与 Resize 变体（depth-matrix）

日期：2026-12-24。对应票 19（AV 感知调度与双模型 RKNN 推理）depth 矩阵子任务。
原始结果在 `results/raw/ablation/depth_matrix/`，新脚本在 `tools/npu/yolo26/depth_matrix_*`。

## 0. 结论摘要

1. **n-depth INT8 768 stretch 纯 PTQ（w8a8 / normal / channel / auto_hybrid=False）精度在门槛边缘，延迟不进 10Hz 模型段预算。**
   NYU train 32 图校准：median δ1 **0.7729**、AbsRel **16.15%**、RMSE 0.5974（δ1≥0.78、AbsRel≤16% 两项都差一点）；
   128 图 NYU train：0.7707 / 16.21%；4 图 COCO val：0.7685 / 16.36%；NYU val 泄漏诊断：0.7620 / 16.71%；
   **Ultralytics 官方 coco8 4 图：0.7807 / 15.75%（刚好过线）**。单 context core0、100 runs：
   p50/p95 **71.99 / 72.22 ms**（AUTO 71.89 / 72.14 ms），RSS 峰值增量 **23.5 MB**（run 增量 16.6 MB），
   weight/internal/dma 5.0 / 9.6 / 16.1 MB。p95 > 70 ms 上限，更高于 60–65 ms 目标。
2. **唯一同时过精度与模型段预算的 depth 配置：n-depth INT8 640×480（W×H）rect + NYU32 校准。**
   median δ1 **0.7848**、AbsRel **15.91%**、RMSE 0.581，p50/p95 **39.35 / 39.64 ms**，RSS 峰值 +16.4 MB。
   16:9 场景模拟（NYU 中心裁剪 640×360 → stretch 到 640×480 → 逆变换回 640×360 对比裁剪 GT）**通过**：n-depth INT8 640×480 δ1 **0.8035** / AbsRel **14.71%**（FP16 640×480 0.8102 / 14.42%；768 FP16 0.8046 / 14.63%）。
   注意：NYU 原图即 640×480，4:3 评测无缩放；16:9 近似 rect（736×416、768×448、640×352）不裁剪、直接 stretch 的精度不行（δ1 0.76 左右）。**640×480 候选成立（含 16:9 拉伸模拟），下一步做机器人真实帧与 2+2 并发验证。**
3. **s-depth 过精度但不进预算。** INT8 768：δ1 0.7865 / 15.35%，p50/p95 93.38 / 93.55 ms；FP16：0.7904 / 15.14%，180.77 / 214.30 ms。
4. **m-depth 沿用既有 654 图结果**：FP16 0.8386 / 12.81%，p50/p95 358.4 / 392.8 ms（AUTO，30 runs；core0 360.3/360.5，50 runs）；
   纯 PTQ INT8 0.8377 / 13.03%，158.13 / 158.21 ms（core0，100 runs）。精度最高但延迟不达 10Hz。
   本工具单 context 峰值 RSS 增量 FP16 151.2 MB、INT8 46.5 MB（2+2 共享 context 既有结果 113.6 MB 不变）。
5. **Resize linear→nearest 可行但无精度收益。** 直接改 ONNX `Resize` 属性（mode=nearest、coordinate_transformation_mode=asymmetric、nearest_mode=floor、去掉 cubic_coeff_a）即可重导出，无需改 Ultralytics 结构。
   n-depth INT8 `nearest_features`（2 个 head 特征 Resize 改 nearest）把 CPU Resize 从 18.17 ms 降到 3.29 ms，profile 总时长 75→61.5 ms；`nearest_all`（3 个全改）CPU Resize 0、profile 64.5 ms。
   精度：nearestfeat 0.7707 / 16.29%，nearestall 0.7664 / 16.51%（linear 0.7729 / 16.15%）。
   实测 canonical 100-run：nearestall 62.80 / 67.42 ms（比 linear 省 ~9 ms）；nearestfeat 在共享板负载下波动大（canonical 74.79 / 78.15；A/B 复测 p50 58.3–72.1、mean 65–68 ms）。
6. **校准域不是“越多越好”。** coco8(4) 0.7807 过线；coco4(4) 0.7685、NYU32 0.7729、NYU128 0.7707、val128 0.7620 均不过；票面引用的「默认 4 图 0.744、128 图 0.797–0.800」在本协议下**没有复现**。
   校准图影响约 ±0.012 δ1，必须固定协议并保持校准/评测分离，不能按 val 选校准集。
7. **10Hz 模型段判断**：seg FP16 p95 ≈63 ms，depth 640×480 INT8 p95 ≈39.6 ms，分开绑核并行时模型段 p95 预计由 seg 决定（≈63 ms，满足 60–65 ms 诊断目标）；
   但固定开销已有 33–38 ms（p95），system p95 粗算 96–101 ms，距硬门槛 100 ms 仍在边缘。同帧并发 + 整链路 system p95 本子任务未测（由 lead/系统票覆盖）。
8. **m-depth INT8 rect（追加）**：4 个裁法全部过精度——736×416 **0.8082/14.35%**、768×448 **0.8107/14.19%**、640×352 **0.7874/15.29%**、640×384 **0.8015/14.67%**；但延迟没有减半：zero-copy p50/p95 分别为 119.7/131.6、89.9/92.7、83.1/84.7、91.8/92.1 ms（640×352 的 standard API p50 61.3 但 p95 89.5）。**均不进 10Hz 模型段预算。**
9. **s-depth INT8 rect（追加）**：736×416 0.7626/16.58%（49.9/50.1 ms）、640×384 0.7670/16.40%（37.7/56.7 ms），**精度均不过**。
10. **n-depth hybrid**：已完成 `accuracy_analysis`（1 张 val 图，build 75.7 s + analysis 65.6 s）；最敏感单层是 `/model.10/m/m.0/attn/MatMul_1_output_0_mm`（exSDPAttention Q·Kᵀ，single cos 0.9784 / rel L2 24.75% / SQNR 12.1 dB），与 m-depth 既有结论一致。**未构建 hybrid 模型**：768 纯 PTQ 已 p95 72.2 ms>70，hybrid 只会更慢；640×480 纯 PTQ 已过，无需 hybrid；按票 hybrid 只对 finalist，且时间/成本高（记录为 blocked/未做）。若后补，预注册配方：2 个 SDPA Q·Kᵀ MatMul（及可选 head 输出/最终 Resize）保持 FP16。

## 1. 环境、权重与协议

### 1.1 环境

| 项 | 值 |
|---|---|
| 板端 | LubanCat-5 RK3588，librknnrt **2.3.2**（`429f97ae6b@2025-04-09T09:09:27`），driver 0.9.8，user-local `/home/cat/.local/lib/librknnrt.so` |
| 板端目录 | `/home/cat/work/npu-bench/t19-depth/`（模型 `models/`、结果 `results/`、脚本/日志在目录内） |
| 转换环境 | x86_64 `/home/yang/rknn232-venv`：rknn-toolkit2 **2.3.2**、ultralytics **8.4.250**、torch 2.4.0+cpu、onnx 1.16.1、opencv 4.11.0.86 |
| 权重来源 | Ultralytics assets v8.4.0（AGPL-3.0）；`yolo26s-depth.pt` 于 2026-12-24 下载 `https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26s-depth.pt` |
| 权重 SHA256 | n-depth `befed1b8561d8b2eaa66274b070cdfc9c44853bda6d6d62a04759f9383af74e9`；s-depth `0ab8fa24504a5efa8dd8dd46870c25146ebd22508c64f5e29656e17c59bc24dd`；m-depth `c0ff310571f0f159436e95a2a4fa3f8c40e1fbf36fac66a211347bd189990165` |
| NPU 共享 | 所有板端运行包 `flock /tmp/t19_npu.lock -c ...`；共享板负载会造成 p95 毛刺，Resize A/B 复测见原始 JSON |

### 1.2 导出配置

- **FP16**：`rk.config(mean_values=[[0,0,0]], std_values=[[255,255,255]], target_platform="rk3588", optimization_level=3)` + `build(do_quantization=False)`。
- **纯 PTQ INT8**：在上式基础上加 `quantized_dtype="w8a8", quantized_algorithm="normal", quantized_method="channel"`，`build(do_quantization=True, dataset=<list>, auto_hybrid=False, rknn_batch_size=1)`。
- 导出脚本 `tools/npu/yolo26/depth_matrix_export.py` 先把 `.pt` 复制到 `out_dir/pt/<name>/` 再 `YOLO.export(format="onnx", imgsz=[H,W], opset=19, simplify=True)`，避免并发/覆盖共享 `weights/*.onnx`。
- **rect 输入可行性**：Ultralytics 8.4.250 的 depth 模型直接支持 `imgsz=[H,W]` 导出（非方形），ONNX 输入/输出自动变为 `[1,3,H,W]` / `[1,1,H,W]`，**不需要**手改 ONNX input 或 DepthPredictor；只需 RKNN 重新构建 + 重新评测。
- **Resize 变体**：由脚本对 ONNX 节点 `/model.23/Resize`、`/model.23/Resize_1`（nearest_features）及 `/model.23/Resize_2`（nearest_all）改属性，`onnx.checker` 通过后重建 RKNN。

### 1.3 校准集（x86，源图像 + SHA256）

| 名称 | 数量 | 来源 / 选取 | SHA256（文件） | 用途 |
|---|---:|---|---|---|
| `nyu_train32.txt` | 32 | NYU train 795 张排序后 `random.Random(0).shuffle` 取前 32 | `38de4c4d3e4b8f69…` | 主校准（n/s 默认） |
| `nyu_train128.txt` | 128 | 同一次 shuffle 前 128（32 ⊂ 128） | `a5ae7e3e68976631…` | 校准数量对比 |
| `coco8_train4.txt` | 4 | 官方 Ultralytics `coco8.zip` 的 `images/train` 4 张 | `a38197c4ead38ff0…` | “官方默认 4 图”代理 |
| `coco4.txt` | 4 | COCO val2017 300 张排序后 `random.Random(0).shuffle` 前 4 | `29f2fb190c91217d…` | 另一个 4 图/域外对照 |
| `nyu_val128_leak_diagnostic.txt` | 128 | NYU **val** 随机 128（仅诊断，**禁止用于选型**） | `2a1a8a79ada77239…` | 校准泄漏敏感性诊断 |

校准与评测严格分离：val 654 不进入任何正式校准；完整列表在 `results/raw/ablation/depth_matrix/calib/`。

### 1.4 精度 / 延迟 / RSS 口径

- **精度**：NYU Depth V2 Eigen val 654（`images/val` 640×480 + `val654/depth/val`）。预处理 `cv2.resize(img,(W,H),INTER_LINEAR)` + RGB，stretch、无 pad/crop；
  逆变换为输出深度图 `bilinear align_corners=True` 回原图尺寸；指标按 Ultralytics `DepthMetrics`（逐图平均，GT∈(0.001,100) m，预测裁剪，median 对齐排除非有限值），报告 raw / median / log-LS。
  脚本 `depth_matrix_eval_depth.py` 是 `eval_depth_board.py` 的 rect 推广（原脚本未改）；用 FP16 768 复测得到 **0.7813 / 15.72% / 0.5727**，与既有 `eval_depth_board.py` 结果完全一致，协议已验证。
- **延迟**：`bench_rknn single`（零拷贝 `rknn_run`、单 context、core0、warmup 10、**100 runs**、无队列），报 p50/p95；AUTO 对照单列。
- **RSS**：`depth_matrix_rss`（新 C++，单 context、零拷贝 IO、一次 run）报 `VmRSS` 与 `VmHWM` 增量；下表用 **VmHWM 峰值增量**（读模型后→run 后），同时记录 `RKNN_QUERY_MEM_SIZE` 的 weight/internal/dma。不同进程/上下文数与既有 pool 口径不可直接对比。
- **门槛**：精度 δ1≥0.78 且 AbsRel≤16%（NYU 654，median，单尺度）；10Hz 模型段诊断目标 60–65 ms、上限 70 ms（不是独立硬门槛，唯一硬门槛是 system p95≤100 ms）。

## 2. 主结果矩阵（NYU 654，单尺度 median；延迟 core0 100 runs）

输入列用 **W×H**（模型文件名同口径；导出参数为 `--imgsz H W`）。

| 模型 | 精度 | 输入 W×H | Resize | 校准 | δ1 | AbsRel | RMSE(m) | p50/p95 (ms) | RSS峰值Δ(MB) | 精度门槛 | 10Hz模型段 | 结论 |
|---|---|---|---|---|---:|---:|---:|---|---:|---|---|---|
| YOLO26n-depth FP16 | FP16 | 768×768 | linear | — | 0.7813 | 15.72% | 0.573 | 133.80 / 134.15 | 44.1 | 过 | 不过 | 基线；相对 ONNX 无损 |
| YOLO26n-depth INT8 c32 | 纯PTQ | 768×768 | linear | NYU32 | 0.7729 | 16.15% | 0.597 | 71.99 / 72.22 | 23.5 | **不过**（差 0.0071 / 0.15pp） | 不过（>70） | 关键结果：不达标 |
| YOLO26n-depth INT8 c128 | 纯PTQ | 768×768 | linear | NYU128 | 0.7707 | 16.21% | 0.598 | 未单测（同结构 ~72） | 同结构 ~23.5 | 不过 | 不过 | 校准加量无增益 |
| YOLO26n-depth INT8 c4 | 纯PTQ | 768×768 | linear | coco8(4) | 0.7807 | 15.75% | 0.581 | 未单测（同结构 ~72） | 同结构 ~23.5 | 过（边缘） | 不过（>70） | 官方默认 4 图可过线，脆弱 |
| YOLO26n-depth INT8 c4b | 纯PTQ | 768×768 | linear | coco4(4) | 0.7685 | 16.36% | 0.600 | 未单测 | 同结构 | 不过 | 不过 | 4 图选择敏感 |
| YOLO26n-depth INT8 valdiag | 纯PTQ | 768×768 | linear | val128（泄漏诊断） | 0.7620 | 16.71% | 0.603 | — | — | 不过 | — | 禁止用于选型 |
| YOLO26n-depth INT8 nearestfeat | 纯PTQ | 768×768 | nearest×2 | NYU32 | 0.7707 | 16.29% | 0.603 | 74.79 / 78.15（A/B 波动大） | 20.8 | 不过 | 不过 | 无精度收益 |
| YOLO26n-depth INT8 nearestall | 纯PTQ | 768×768 | nearest×3 | NYU32 | 0.7664 | 16.51% | 0.615 | 62.80 / 67.42 | 20.8 | 不过 | p95 在 70 内 | 省 ~9ms，精度掉更多 |
| YOLO26n-depth FP16 nearestfeat | FP16 | 768×768 | nearest×2 | — | — | — | — | 127.72 / 128.13 | 44.1 | — | 不过 | 仅延迟对照 |
| YOLO26n-depth FP16 nearestall | FP16 | 768×768 | nearest×3 | — | — | — | — | 119.26 / 121.12 | （同结构 ~44） | — | 不过 | 仅延迟对照 |
| YOLO26n-depth INT8 | 纯PTQ | 768×448 | linear | NYU32 | 0.7589 | 16.75% | 0.608 | 42.40 / 43.94 | 17.8 | 不过 | 过 | 16:9 近似 rect 精度不行 |
| YOLO26n-depth FP16 | FP16 | 768×448 | linear | — | 0.7654 | 16.72% | 0.597 | 78.66 / 79.16 | 30.5 | 不过 | 不过 | FP16 也过不了精度 |
| YOLO26n-depth INT8 | 纯PTQ | 736×416 | linear | NYU32 | 0.7607 | 16.82% | 0.604 | 39.51 / 39.71 | 16.8 | 不过 | 过 | 最接近 16:9 仍不过 |
| **YOLO26n-depth INT8** | **纯PTQ** | **640×480** | **linear** | **NYU32** | **0.7848** | **15.91%** | **0.581** | **39.35 / 39.64** | **16.4** | **过** | **过** | **当前最佳 n-depth 10Hz 候选（注意 4:3 与机器人 16:9 差异）** |
| YOLO26n-depth FP16 | FP16 | 640×480 | linear | — | 0.7830 | 15.99% | 0.578 | 70.53 / 70.67 | 28.1 | 过（边缘） | 边缘（≈70） | FP16 备选 |
| YOLO26n-depth INT8 | 纯PTQ | 640×352 | linear | NYU32 | 0.7556 | 16.95% | 0.618 | 30.03 / 30.25 | 14.7 | 不过 | 过 | 重建为横版 640W×352H 后仍不过 |
| YOLO26n-depth FP16 | FP16 | 640×352 | linear | — | 0.7558 | 17.12% | 0.618 | 51.73 / 56.38 | 23.4 | 不过 | 过 | 横版 FP16 也不过 |
| YOLO26s-depth FP16 | FP16 | 768×768 | linear | — | 0.7904 | 15.14% | 0.561 | 180.77 / 214.30 | 77.3 | 过 | 不过 | s 精度更稳但太慢 |
| YOLO26s-depth INT8 c32 | 纯PTQ | 768×768 | linear | NYU32 | 0.7865 | 15.35% | 0.569 | 93.38 / 93.55 | 29.7 | 过 | 不过（>70） | 过精度，延迟不达 |
| YOLO26s-depth INT8 | 纯PTQ | 736×416 | linear | NYU32 | 0.7626 | 16.58% | 0.594 | 49.93 / 50.06 | 22.7 | 不过 | p95 过 | 精度不过 |
| YOLO26s-depth INT8 | 纯PTQ | 640×384 | linear | NYU32 | 0.7670 | 16.40% | 0.589 | 37.71 / 56.69 | 20.6 | 不过 | p95 过 | 精度不过 |
| YOLO26m-depth INT8 | 纯PTQ | 736×416 | linear | NYU32 | 0.8082 | 14.35% | 0.570 | 119.68 / 131.61（std 117.32/121.41） | 33.0 | 过 | 不过 | 精度过、延迟不达 |
| YOLO26m-depth INT8 | 纯PTQ | 768×448 | linear | NYU32 | 0.8107 | 14.19% | 0.569 | 89.93 / 92.70（std 132.59/141.94） | 35.0 | 过 | 不过 | 精度过、延迟不达 |
| YOLO26m-depth INT8 | 纯PTQ | 640×352 | linear | NYU32 | 0.7874 | 15.29% | 0.589 | 83.14 / 84.72（std 61.31/89.47） | 28.8 | 过 | 不过（zc/std p95 均 >70） | 精度过、延迟不达 |
| YOLO26m-depth INT8 | 纯PTQ | 640×384 | linear | NYU32 | 0.8015 | 14.67% | 0.575 | 91.75 / 92.06（std 92.22/92.67） | 29.7 | 过 | 不过 | 精度过、延迟不达 |
| YOLO26m-depth FP16（既有） | FP16 | 768×768 | linear | — | 0.8386 | 12.81% | 0.534 | 358.4 / 392.8（AUTO 30；core0 360.3/360.5） | 151.2 | 过 | 不过 | 非实时高精度 |
| YOLO26m-depth INT8（既有纯PTQ） | 纯PTQ | 768×768 | linear | NYU32 | 0.8377 | 13.03% | 0.540 | 158.13 / 158.21 | 46.5 | 过 | 不过 | 既有结论不变 |

补充：
- n-depth INT8 768 的 n=100 100-run 分布：mean 71.531、p50 71.988、p95 72.223、p99 72.253、max 72.264 ms（core0）；AUTO：p50 71.888 / p95 72.139 ms。`std_api_ms` p50 72.67 ms。
- n-depth INT8 768 校准敏感：NYU32/128 与 coco4 均不过，coco8 刚好过（δ1 0.7807、AbsRel 15.75%）。所有 768 INT8 模型结构与算子相同，未逐校准版本重复测延迟。
- RSS 峰值增量与 `mem`（weight/internal/dma MB）：n INT8 768 23.5 / 5.0+9.6+16.1；n FP16 768 44.1 / 9.9+29.2+41.2；n INT8 640×480 16.4 / 5.0+5.0+11.4；n FP16 640×480 28.1 / 9.9+15.2+26.8；s INT8 29.7 / 11.6+10.1+23.4；s FP16 77.3 / 23.0+51.8+77.2；m INT8 46.5 / 21.2+22.5+46.1；m FP16 151.2 / 42.2+117.0+162.6。
- FP16 768 基线 654 图 raw/median/log-LS：0.5286/0.7813/0.8277 δ1，AbsRel 30.48%/15.72%/13.54%，RMSE 0.8046/0.5727/0.5058。n INT8 768 c32：0.5486/0.7729/0.8110 δ1，AbsRel 29.08%/16.15%/14.45%。
- 640×480 INT8：raw 0.5982/24.83%/0.7748，median 0.7848/15.91%/0.5809，log-LS 0.8270/13.63%/0.5049。
- m-depth 654 图精度来自既有 `results/raw/int8_alt/`（`fp16_654.json`、`int8_pure_654.json`），延迟/RSS 参照既有 `single_*` 与本次 `rss_m_*`；未重跑评测。

## 3. rect 输入（32 对齐）实测与可行性

- **结论**：Ultralytics depth 直接支持 `imgsz=[H,W]` 导出，无需改图；但是否值得取决于宽高比：
  - 16:9 近似 rect（736×416、768×448、640×352）在 NYU 4:3 上采用 stretch、无 pad/crop，精度均低于门槛（INT8 δ1 0.759–0.761，FP16 0.765–0.766）；不适合直接替代 768 stretch。
  - 4:3 rect **640×480** 同时过了精度与模型段预算（INT8 0.7848/15.91%，39.64 ms；FP16 0.7830/15.99%，70.67 ms）。NYU 原图即 640×480，评测无缩放；部署到 1536×864（16:9）仍需 resize 到 640×480（会改变宽高比）或改为 letterbox。**16:9 相机上的精度未验证。**
  - 由于 768 stretch 基线本身把 4:3 NYU 拉成 1:1，640×480 的“无缩放”评测相对有利；这是协议允许的 rect 变体，但选型时必须和机器人域帧一起看。
- **逆变换一致**：`depth_matrix_eval_depth.py` 对所有 rect 统一用 `cv2.resize(img,(W,H))`（stretch、无 pad/crop），输出 bilinear align_corners=True 回原图 640×480；没有 pad/crop，因此没有额外的 pad 反变换。
- **方向修正记录**：第一次 `640×352` 误按 `imgsz=[640,352]`（H=640、W=352）导出，实际是 352×640 竖版；已改为 `imgsz=[352,640]` 重导 FP16/INT8 并重新评测/测时（旧结果已被覆盖，不进入结论）。所有其他 rect 均按 W×H 命名（736×416 为 H=416,W=736；640×480 为 H=480,W=640）。
- **640×352（W×H，横版 640W×352H，重建后）**：INT8 δ1 0.7556 / AbsRel 16.95% / RMSE 0.618，p50/p95 30.03/30.25 ms；FP16 0.7558 / 17.12% / 0.618，51.73/56.38 ms。两者精度均低于门槛；竖版旧结果（0.7602/17.26%）已作废，不进入结论。

## 4. Resize linear→nearest（n-depth，768）

### 4.1 可行性
- 官方 Ultralytics depth 图有 5 个 Resize：2 个 backbone nearest（NPU）+ 3 个 head linear align_corners（CPU）。直接改 ONNX 属性（`mode=nearest`、`coordinate_transformation_mode=asymmetric`、`nearest_mode=floor`、删 `cubic_coeff_a`）后 `onnx.checker` 通过，RKNN 2.3.2 正常构建（文件 7,040,658 / 7,041,874 B，与 linear 7,029,138 B 接近），输出契约不变（INT8 `output0 [1,768,768,1]`）。**结论：在不改官方模型结构的前提下技术上可行。**
### 4.2 逐层 profile（n-depth INT8 768，core0，`RKNN_LOG_LEVEL=4`，单次）
| 变体 | CPU Resize | NPU Resize | profile 总时长(ms) | 备注 |
|---|---:|---:|---:|---|
| linear（基线） | **18.17 ms**（3 层：3.03 + 11.95 + 3.20） | 0.24 ms | ~75.2 | CPU 另 OutputOperator 1.82、Exp 0.34；与实测 ~72 ms 一致（profile 有日志开销） |
| nearest_features | 3.29 ms（仅 Resize_2） | 0.79 ms | ~61.5 | Resize/Resize_1 已在 NPU；OutputOperator 1.84 |
| nearest_all | 0 ms | 1.91 ms | ~64.5 | 3 个 Resize 全在 NPU；OutputOperator 6.70、Exp 1.83 |
（原始 CSV 在 `results/raw/ablation/depth_matrix/profiles/`，日志 `.log.gz` 同目录。）
### 4.3 实测精度/延迟
- 精度：nearest_features 0.7707/16.29%/0.6028，nearest_all 0.7664/16.51%/0.6152，均低于 linear 0.7729/16.15%。
- 延迟：nearest_all INT8 canonical p50/p95 **62.80/67.42 ms**（比 linear 71.99/72.22 省约 9 ms）；A/B 复测 nearestall p50 66.25/63.06、mean 63.79/62.29 ms，linear p50 72.06、mean 73.33 ms。nearest_features canonical 74.79/78.15 ms，A/B 复测 p50 58.32/72.11、mean 65.09/68.23 ms，1-run profile 64.1 ms——波动大，不能稳定兑现。
- FP16 对照：nearest_all 119.26/121.12 ms，nearest_features 127.72/128.13 ms，linear 133.80/134.15 ms（nearest_all 省 ~14 ms）。
- **判定**：Resize nearest 是真实的 CPU→NPU 迁移（profile 证实），但 RK3588 上 nearest Resize 的 NPU 代价、额外 OutputOperator 与共享负载噪声抵消了部分收益；精度还略降。**不作为 768 方案的首选**；若 640×480 rect 也要再压延迟，可单独对该 rect 测 nearest（未做）。

## 5. 校准域对比（n-depth INT8 768 stretch，654 图）

| 校准集 | 数量 | δ1 | AbsRel | RMSE | 过门槛 | 备注 |
|---|---:|---:|---:|---:|---|---|
| coco8（官方 4 图） | 4 | **0.7807** | 15.75% | 0.581 | 是（刚好） | 默认 4 图可过线，但脆弱 |
| coco4（COCO val 4 图） | 4 | 0.7685 | 16.36% | 0.600 | 否 | 4 图换一批就掉 0.012 δ1 |
| NYU train 32 | 32 | 0.7729 | 16.15% | 0.597 | 否（差 0.0071/0.15pp） | 主校准 |
| NYU train 128 | 128 | 0.7707 | 16.21% | 0.598 | 否 | 加量无增益，反而略降 |
| NYU val 128（泄漏诊断） | 128 | 0.7620 | 16.71% | 0.603 | 否 | **校准/评测分离的必要性**：val 泄漏未带来提升 |

- 本表说明票面「官方默认 4 图 δ1≈0.744、NYU 128 图 0.797–0.800」**未能复现**；我们的 c128 为 0.7707、coco8 为 0.7807。差异可能来自旧实验的评测子集/输出后处理/配置不同，**不能引用旧数字作为 n-depth INT8 已过门槛的依据**。
- auto_hybrid=True（官方 RKNN export 默认，`auto_hybrid_cos_thresh=0.999`）会把权重留在 FP16；m-depth 已证实该配置精度/延迟都接近 FP16（见 `results/mdepth_evaluation.md`）。本子任务纯 PTQ 规范不采用；未对 n-depth 做 hybrid（见 §7）。

### 5.1 16:9 场景模拟（lead 追加验证，NYU val 654）

协议：NYU 原图 640×480 中心裁剪为 16:9 的 640×360 → stretch 到模型输入（n 640×480 模型为 640×480；参考 768 模型为 768×768）→ 推理 → 输出 bilinear align_corners=True 逆变换回 640×360 → 与裁剪后的 GT 用同一 DepthMetrics 协议比较。模拟机器人 1536×864（16:9）→ 640×480（4:3）stretch 的宽高比变化。脚本 `depth_matrix_eval_16x9.py`。

| 模型 | 输入 | 裁剪 | δ1 (median) | AbsRel | RMSE | raw δ1/AbsRel | log-LS δ1/AbsRel | 过 δ1≥0.78/AbsRel≤16% |
|---|---|---|---:|---:|---:|---|---|---|
| n-depth INT8 640×480 c32 | 640×480 | 640×360 | **0.8035** | **14.71%** | 0.552 | 0.5700 / 26.92% | 0.8524 / 12.50% | **过** |
| n-depth FP16 640×480 | 640×480 | 640×360 | **0.8102** | **14.42%** | 0.543 | 0.5949 / 25.28% | 0.8592 / 12.25% | **过** |
| n-depth FP16 768（参考） | 768×768 | 640×360 | **0.8046** | **14.63%** | 0.543 | 0.6339 / 22.17% | 0.8472 / 12.57% | **过** |

- **结论**：16:9 拉伸模拟没有击穿 640×480 候选；INT8 640×480 在模拟中 δ1 0.8035 / AbsRel 14.71%，比 4:3 原图评测（0.7848/15.91%）还好，FP16 640×480 与 768 FP16 也过。因此 640×480 候选成立（仍需真实机器人帧 + 2+2 并发 + system p95 实测）。
- 说明：这是 NYU 分布上的裁剪模拟，不是机器人真实场景；裁剪去掉了上下 25% 内容，但由于深度指标是 per-image 像素平均，不能完全代表机器人域。

### 5.2 m-depth / s-depth rect（lead 追加）

| 模型 | 校准 | 输入 W×H | δ1 (median) | AbsRel | RMSE | 延迟 zc p50/p95 (ms) | standard API p50/p95 (ms) | RSS峰值Δ(MB) | 判定 |
|---|---|---|---:|---:|---:|---|---|---:|---|
| m-depth INT8 | NYU32 | 736×416 | 0.8082 | 14.35% | 0.570 | 119.68 / 131.61 | 117.32 / 121.41 | 33.0 | 精度过、延迟不达 |
| m-depth INT8 | NYU32 | 768×448 | 0.8107 | 14.19% | 0.569 | 89.93 / 92.70 | 132.59 / 141.94 | 35.0 | 精度过、延迟不达 |
| m-depth INT8 | NYU32 | 640×352 | 0.7874 | 15.29% | 0.589 | 83.14 / 84.72 | 61.31 / 89.47 | 28.8 | 精度过、p95 不达 |
| m-depth INT8 | NYU32 | 640×384 | 0.8015 | 14.67% | 0.575 | 91.75 / 92.06 | 92.22 / 92.67 | 29.7 | 精度过、延迟不达 |
| s-depth INT8 | NYU32 | 736×416 | 0.7626 | 16.58% | 0.594 | 49.93 / 50.06 | — | 22.7 | 精度不过 |
| s-depth INT8 | NYU32 | 640×384 | 0.7670 | 16.40% | 0.589 | 37.71 / 56.69 | — | 20.6 | 精度不过 |

- **m-depth INT8 rect**：4 个裁法精度全部过门槛（0.787–0.811 / 14.2–15.3%），但延迟没有按计算量近似减半（768 方图 p95 158 ms → rect p95 85–132 ms，最好也只有 84.7 ms p95，仍 >70 ms）。**没有 m-depth rect 能进 10Hz 模型段预算**；距离 lead 期望的“接近 60ms”仍有差距。
- 延迟口径异常：m-depth 768×448 的 zero-copy（89.9/92.7 ms）明显快于 standard API（132.6/141.9 ms），而 m-depth 640×352 相反（zero-copy 83.1/84.7，standard p50 61.3 / p95 89.5）。说明 RKNN 2.3.2 在 rect 形状下两种 IO 路径的布局/搬运开销不同，**生产必须按实际 IO 路径复测**；zc 与 std 都未达到 p95 ≤70 ms（640×352 std p50 61.3 但 p95 89.5）。
- **s-depth INT8 rect**：736×416 与 640×384 延迟 p95 50.1 / 56.7 ms 已进入 70 ms 内，但精度 0.7626/16.58% 与 0.7670/16.40% 均不达门槛；s-depth 的 0.7865 余量在 16:9/5:3 rect 上没保住。
- 所有 m/s rect 模型均为纯 PTQ w8a8/normal/channel、本任务固定的 NYU32 校准列表（`calib/nyu_train32.txt`；旧 m-depth 校准列表未落盘，配方相同）、stretch、无 pad/crop；654 图评测与 100-run core0 延迟；模型 SHA 见 `manifests/`。

### 5.3 n-depth INT8 accuracy_analysis（敏感层）与 hybrid 状态

- 运行：`depth_matrix_accuracy_analysis.py`，n-depth ONNX（n_depth_768_stretch_int8_c128_nyu.onnx，图与 c32 相同）+ NYU32 校准 + 1 张 val 图 `nyu_0000.jpg`；build 75.7 s，analysis 65.6 s，ret=0。原始 `accuracy_analysis/error_analysis.txt`、`error_summary.json`。
- 最敏感单层 top-5（single-layer cosine / 相对 L2 / SQNR）：
  1. `exSDPAttention /model.10/m/m.0/attn/MatMul_1_output_0_mm`：0.9784 / **24.75%** / **12.1 dB** ← SDPA Q·Kᵀ MatMul
  2. `Concat /model.15/Concat_output_0`：0.9955 / 9.45% / 20.5 dB
  3. `exSwish /model.4/cv2/act/Mul_output_0`：0.9970 / 7.58% / 22.4 dB
  4. `Conv /model.22/m.0/m.0.1/attn/pe/conv/Conv_output_0`：0.9974 / 7.17% / 22.9 dB
  5. `Conv /model.16/cv1/conv/Conv_output_0`：0.9980 / 6.25% / 24.1 dB
- 结论：最敏感点与 m-depth 既有实验锁定的 2 个 SDPA Q·Kᵀ MatMul 一致，其余层误差明显更小。
- **hybrid 未构建（blocked/未做）**：768 纯 PTQ 已经 p95 72.2 ms >70 ms，加入 FP16 层只会更慢，不可能是 10Hz finalist；640×480 纯 PTQ 已同时过精度和延迟，无需 hybrid；按票 19 “hybrid 只对达精度门槛的 finalist”，且 hybrid step1/2 成本高，本子任务未做。若后补，预注册配方：把 2 个 SDPA Q·Kᵀ MatMul（以及可选的 head 输出/最终 Resize）设为 FP16，先验证精度增益是否 ≥0.007 δ1 且延迟增幅可接受。

## 6. 10 Hz 预算判断（模型级）

- 单 context 实测（core0，100 runs）：depth 768 stretch FP16 134.2 ms → INT8 72.2 ms（2.28× 同 m-depth 规律）；rect 640×480 INT8 39.6 ms；736×416 INT8 39.7 ms；768×448 INT8 43.9 ms；s INT8 93.6 ms；m INT8 158.2 ms。
- 模型段诊断目标 60–65 ms（上限 70 ms）下：**只有 n-depth INT8 的 rect 640×480 / 736×416 / 768×448、以及 nearestall 768（67.4 ms）单模型 p95 在 70 ms 内**。其中只有 640×480 过精度；nearestall 768 精度 0.7664 不过；736×416/768×448 精度 0.76 左右不过。
- 与 seg FP16（p95 ≈63 ms）同帧、分核并行时，若两者无显著互相干扰，模型段 p95 ≈ max(63, 39.6) ≈ 63 ms；但共享板载负载下 seg/depth 互相影响需要 2+2 实测（本子任务未测；既有 FP16 2+2 数据不能直接外推）。system 还有 33–38 ms 固定开销，**100 ms 硬门槛仍可能被突破**，必须整链路实测。
- **m-depth INT8 rect 与 s-depth INT8 rect 均不改变上述结论**：m rect 精度全过但 p95 84.7–131.6 ms（zc）>70；s rect p95 50.1/56.7 ms 但精度 0.7626/0.7670 不过。
- **给 lead 的结论**：n-depth INT8 768 stretch 不能直接进 10Hz 预算（72.2 ms > 70 ms；精度 NYU 校准不过）；**n-depth INT8 640×480 rect 是当前唯一同时过精度门槛且 p95≈40 ms 的候选，16:9 裁剪拉伸模拟也过（0.8035/14.71%），候选成立**。下一步需机器人真实 16:9 帧 + 2+2 并发 p95 + system p95 实测；若不接受 640×480 输入，则 n-depth 路线在 10Hz 内没有可选配置，需要切到其他优化（剪枝/蒸馏或接受更大预算）。

## 7. 未测 / 未做 / blocked

- **n-depth hybrid**：`accuracy_analysis` 已完成（见 §5.3，最敏感层为 SDPA Q·Kᵀ MatMul）；hybrid 模型构建未做/blocked（768 纯 PTQ 已超延迟上限，hybrid 只会更慢；640×480 纯 PTQ 已过，无需 hybrid；按票 19 hybrid 只对 finalist，且 step1/2 成本高）。m-depth 的 hybrid 五档已有既有实验（`results/raw/int8_alt/h5_*`、`h6_*`），结论为精度无收益且变慢，不复述。
- **QAT**：未做（工具链/时长，按票为条件项）。
- **c128/coco8/coco4 模型的单独延迟**：未逐模型重测，均为同一 n-depth 768 INT8 图结构，按 c32 的 71.99/72.22 ms 参考；如需严格可补测（每模型 ~10 s）。
- **nearest 的 rect 变体**：未做（仅在 768 方图做 Resize 对比）；640×480 已 39.6 ms，优先级低。
- **16:9 场景模拟已完成**（NYU 中心裁剪 640×360，n INT8/FP16 640×480 与 768 FP16，全部过门槛）；**真实机器人 16:9 帧精度、2+2 并发 p95、system p95** 仍未测。
- **m-depth FP16/INT8 768 的延迟/RSS 复用既有结果**，本次只补了 `depth_matrix_rss` 单 context 峰值（151.2/46.5 MB）；未重跑 768 方图 654 评测。m-depth INT8 的 4 个 rect 变体已新测精度/延迟/RSS（§5.2）。
- 板上模型文件校验：24 个 model 的 SHA256 与 manifest 全部一致（`board/models/**/*.manifest.json`），所有 `results/*.json` 已回传工作区。

## 8. 复现命令

```bash
# x86 导出（示例：n-depth 768 INT8 NYU32；--imgsz 为 H W）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/depth_matrix_export.py \
  --weights /home/yang/rknn232/weights/yolo26n-depth.pt --imgsz 768 768 \
  --name n_depth_768_stretch_int8_c32_nyu --mode int8 \
  --calib-list /home/yang/rknn232/t19-depth/calib/nyu_train32.txt \
  --out-dir /home/yang/rknn232/t19-depth/models
# rect：--imgsz 480 640（H=480,W=640）；nearest：--resize-variant nearest_features|nearest_all

# 板端精度（654 图；rect 把 H W 换成对应值）
python3 depth_matrix_eval_depth.py --model models/n_depth_768_stretch_int8_c32_nyu.rknn \
  --images /home/cat/work/npu-bench/images/val --depths /home/cat/work/npu-bench/val654/depth/val \
  --imgsz 768 768 --out results/eval_n_768_int8_c32_nyu.json

# 16:9 场景模拟（中心裁剪 640×360 → stretch → 逆变换回裁剪；n INT8 640×480 示例）
python3 depth_matrix_eval_16x9.py --model models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
  --images /home/cat/work/npu-bench/images/val --depths /home/cat/work/npu-bench/val654/depth/val \
  --imgsz 480 640 --crop 360 640 --out results/eval16x9_n_640x480_int8_c32_nyu.json

# 敏感层 accuracy_analysis（x86，n-depth INT8；1 张 val 图）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/depth_matrix_accuracy_analysis.py \
  --onnx /home/yang/rknn232/t19-depth/models/onnx/n_depth_768_stretch_int8_c128_nyu.onnx \
  --calib-list /home/yang/rknn232/t19-depth/calib/nyu_train32.txt \
  --image /home/yang/rknn232/nyu_official/data/nyu-depth-png/images/val/nyu_0000.jpg \
  --out-dir /home/yang/rknn232/t19-depth/acc_n_int8

# 板端延迟（100 runs，core0；全部用 flock 包住）
flock /tmp/t19_npu.lock -c "../bench_rknn single --model models/n_depth_768_stretch_int8_c32_nyu.rknn \
  --core 0 --runs 100 --warmup 10 --json results/single_n_768_int8_c32_nyu_core0.json"

# RSS 峰值增量工具（新 C++，单 context 零拷贝）
g++ -O2 -std=c++17 depth_matrix_rss.cpp -I/home/cat/.local/include \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o depth_matrix_rss
flock /tmp/t19_npu.lock -c "./depth_matrix_rss models/n_depth_768_stretch_int8_c32_nyu.rknn" \
  > results/rss_n_768_int8_c32_nyu.json

# Resize 逐层 profile
RKNN_LOG_LEVEL=4 flock /tmp/t19_npu.lock -c "../bench_rknn single --model models/n_depth_768_stretch_int8_c32_nyu.rknn \
  --core 0 --runs 1 --warmup 1" > logs/profile_n_int8_linear.log 2>&1
python3 tools/npu/yolo26/parse_rknn_profile.py profile_n_int8_linear.log --prefix n_int8_linear
```

## 9. 文件清单

- 脚本（新，未改既有脚本）：`tools/npu/yolo26/depth_matrix_export.py`、`depth_matrix_eval_depth.py`、`depth_matrix_eval_16x9.py`、`depth_matrix_rss.cpp`、`depth_matrix_accuracy_analysis.py`
- 原始结果：`tools/npu/yolo26/results/raw/ablation/depth_matrix/`
  - `manifests/`：24 个 RKNN 构建 manifest（含 rknn/onnx/weights SHA256、校准集、构建时间）
  - `calib/`：5 个校准列表
  - `board/results/`：板端 `eval_*.json`、`eval16x9_*.json`、`single_*.json`、`rss_*.json`、`ab_*.json`（含 A/B 复测）
  - `accuracy_analysis/`：n-depth INT8 `error_analysis.txt`、`error_summary.json`、`run_info.json`
  - `board/models/*.manifest.json`、`profiles/`（ops/layers CSV + 原始日志 gz）
  - `ref/`：m-depth 既有 654 评测/延迟/内存 JSON 与 `m_int8_normal_channel_w8a8_100lim.json`
- 板端模型（不入库）：`/home/cat/work/npu-bench/t19-depth/models/`，SHA256 见 `manifests/*.manifest.json` 与正文。
