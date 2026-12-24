# YOLO26m-depth 追加评估（FP16 / INT8，RK3588）

评估日期：2026-12-20。目的：判断 `YOLO26m-depth`（768，metric）FP16 或 INT8 能否同时满足
**AbsRel ≤10%、δ1 ≥0.85、单帧 p95 ≤250 ms**（票 01/19 原验收阈值）。原始结果见 `results/raw/*mdepth*.json`。
2026-12-20 决策：深度验收阈值调整为 **δ1 ≥0.78、AbsRel ≤16%**（单尺度中位对齐），票 01 关闭；
实时路径保留 `YOLO26n-depth` FP16。

## 结论

**按原阈值不能同时满足；按调整后阈值，m-depth FP16 精度达标，但仍不满足实时延迟/吞吐/内存要求。**
FP16 与 INT8 在原三项阈值下均未同时满足；且 m-depth 比 n-depth 慢约 2.7×、内存高约 2–3×，
在 RK3588 上不适合作为 10 fps 实时感知模型。

| 指标 | 原阈值 | m-depth FP16 | m-depth INT8 | 判定（原阈值） |
|---|---:|---:|---:|---|
| 深度 δ1（单尺度，median 对齐，NYU val 654） | ≥0.85 | 0.8386 | 0.6911 | **均未达标** |
| 深度 AbsRel（同上） | ≤10% | 12.81% | 20.93% | **均未达标** |
| 深度 δ1 / AbsRel（log-LS 对齐） | — | 0.8669 / 11.96% | 0.8038 / 14.49% | δ1 FP16 过，AbsRel 仍不达标 |
| 单 context `rknn_run` p50 / p95（零拷贝） | p95 ≤250 ms | 358.4 / 392.8 ms | 359.7 / 360.7 ms | **均未达标** |
| 10 fps 双模型并发 2+2 AUTO（window=4，10 s） | 10 fps、p95 ≤250 ms | 4.99 fps，丢 47/100，e2e p95 773.9 ms | 5.10 fps，丢 46/100，e2e p95 766.4 ms | **均未达标** |
| 2+2 推理峰值 RSS 增量 | ≤256 MB | 366.5 MB（init 236.2 MB） | 732.3 MB（init 198.6 MB） | **均超限** |

按调整后精度阈值（δ1 ≥0.78 / AbsRel ≤16%，单尺度中位对齐）：FP16 精度通过（0.8386 / 12.81%），
INT8 不通过（0.6911 / 20.93%）；延迟、10 fps 并发与内存项 FP16/INT8 均不通过。

## 环境与方法

- 板端/转换环境与票 01 相同：librknnrt 2.3.2（user-local）、rknn-toolkit2 2.3.2、ultralytics 8.4.250、torch 2.4.0+cpu。
- 权重：官方 Ultralytics assets v8.4.0 `yolo26m-depth.pt`（23.3M 参数，46,926,343 B）。
- FP16：`YOLO.export(format="rknn", name="rk3588", imgsz=768, quantize=16)`，模型 47,898,232 B。
- INT8：同 ONNX 图 + `rknn.config(mean=0,std=255,target=rk3588,auto_hybrid_cos_thresh=0.999)` +
  `rknn.build(do_quantization=True, dataset=32 张 NYU train 图, auto_hybrid=True)`，模型 47,704,210 B。
  注意：auto_hybrid 后 weight 内存 44.07 MB（FP16 为 44.21 MB），基本未压缩权重，只降低 internal
  （122.7→84.9 MB），因此速度几乎不变且精度下降。
- 精度协议：官方 NYU Depth V2 Eigen val 654 图，stretch 768 RGB，输出 bilinear align_corners=True，
  Ultralytics DepthMetrics 逐图平均（median 对齐 / log-LS 对齐 / raw）。
- 并发测试：seg 用 `yolo26n-seg-rk3588.rknn`，depth 用 m-depth；2+2 AUTO，window=4，目标 10 fps。

## 精度结果（NYU Depth V2 Eigen val，654 图）

| 模型 / 协议 | δ1 | AbsRel | RMSE (m) |
|---|---:|---:|---:|
| 官方 ONNX FP32，raw | 0.7161 | 18.58% | 0.6393 |
| 官方 ONNX FP32，median 对齐 | 0.8394 | 12.79% | 0.5336 |
| 官方 ONNX FP32，log-LS 对齐 | 0.8668 | 11.97% | 0.4878 |
| RKNN FP16，raw | 0.7188 | 18.43% | 0.6386 |
| RKNN FP16，median 对齐 | 0.8386 | 12.81% | 0.5338 |
| RKNN FP16，log-LS 对齐 | 0.8669 | 11.96% | 0.4876 |
| RKNN INT8，raw | 0.5817 | 23.55% | 0.8261 |
| RKNN INT8，median 对齐 | 0.6911 | 20.93% | 0.7065 |
| RKNN INT8，log-LS 对齐 | 0.8038 | 14.49% | 0.5132 |

- RKNN FP16 与官方 ONNX FP32 一致（δ1 差 0.0008，AbsRel 差 0.02 个百分点）。
- INT8 相比 FP16：median δ1 −0.1475、AbsRel +8.12 个百分点；log-LS δ1 −0.0631、AbsRel +2.53 个百分点。
- 官方文档单尺度 m-depth δ1 0.840 与本表 0.8394 一致；官方 TTA（多尺度+hflip+log-LS）为
  δ1 0.921 / AbsRel 8.9%，但 TTA 需多次推理，延迟远高于实时预算。

## 延迟 / 吞吐 / 内存结果

| 指标 | m-depth FP16 | m-depth INT8 |
|---|---:|---:|
| 单 context 零拷贝 `rknn_run` p50 / p95 | 358.40 / 392.84 ms | 359.74 / 360.69 ms |
| 单 context 标准 API p50 / p95 | 375.59 / 412.28 ms | 336.44 / 359.64 ms |
| 2+2 AUTO 10 fps 10 s：提交/完成/丢弃 | 100/53/47 | 100/54/46 |
| 2+2 AUTO 10 fps：实际 fps / e2e p95 | 4.99 fps / 773.9 ms | 5.10 fps / 766.4 ms |
| 2+2 AUTO 最大吞吐（window=16，8 s） | 5.00 fps | 5.00 fps |
| 每 depth context 内存（weight / internal / dma） | 44.2 / 122.7 / 170.5 MB | 44.1 / 84.9 / 132.5 MB |
| 2+2 init-only RSS 增量 | 236.2 MB | 198.6 MB |
| 2+2 推理峰值 RSS 增量（pool 10s） | 366.5 MB | 732.3 MB（观察值，疑似 runtime 并发分配/泄漏） |

## 判断与建议

1. **m-depth FP16**：按原阈值单尺度精度未达 δ1≥0.85 / AbsRel≤10%（median 0.839/12.8%；log-LS 0.867/12.0%）；
   按调整后阈值 δ1≥0.78 / AbsRel≤16% 精度达标，但单帧 p95 392.8 ms 仍超过 250 ms，10 fps 双模型并发只能跑约 5 fps（丢 47%），推理峰值内存 366.5 MB 超 256 MB。
2. **m-depth INT8**：auto_hybrid 下权重基本保持 FP16，延迟几乎不变（~360 ms p95），精度反而显著下降
   （median δ1 0.691/AbsRel 20.9%），内存未改善到可接受范围（pool 观察值 732 MB）。
3. **同时满足三项不可行**：若用官方 TTA 把精度拉到 0.921/8.9%，延迟会成倍增加，更不可能满足 p95≤250 ms；
   即使加大/多样化 INT8 校准集并手工调量化（不用 auto_hybrid 全 FP16 回退）改善精度，NPU 算力仍受
   FLOPs（130.4B vs n-depth 46.9B）限制，FP16 单次 358 ms 已超预算。
4. **决策（2026-12-20）**：实时感知继续用 `YOLO26n-depth` FP16（seg+depth 10 fps p95 144 ms，内存达标），
   接受其单尺度精度基线（δ1 0.781 / AbsRel 15.7%）并将验收阈值调整为 δ1 ≥0.78 / AbsRel ≤16%；
   m-depth 不用于实时路径，仅作非实时高精度候选（离线/低帧率 TTA）或升级硬件后评估。

---

## 更正（2026-12-22）：上面的 INT8 结论作废，m-depth 纯 PTQ INT8 已满足实时全部口径

> 本节是后续实验的结论，**不改写上面的原始记录**。上面的表与数字保持 2026-12-20 当时的样子。
> 原始测量数据见 `tools/npu/yolo26/results/raw/int8_alt/`（旧 effort 文档已清理，保留原始数据）。

### 错在哪

上面第 2、3 条的 INT8 判断有两个错误，都已用板端实测推翻：

1. **"auto_hybrid 下权重基本保持 FP16" 被当成了 "INT8 不行"** —— 实际是那个配置本身没量化。
   `auto_hybrid_cos_thresh=0.999` 把权重留在 FP16（44.07 MB，接近全 FP16 的 44.21 MB），所以既不提速
   也不保精度。**换纯 PTQ INT8（`quantized_dtype='w8a8'`、`quantized_algorithm='normal'`、
   `quantized_method='channel'`、32 图校准、`auto_hybrid=False`）后，一次就同时解决了延迟和精度。**
2. **"NPU 算力仍受 FLOPs 限制，FP16 358 ms 已超预算" 混淆了 FP16 与 INT8 的算力** ——
   FP16 358 ms 是 FP16 路径的耗时，INT8 是 158 ms，两者不是同一件事。

另外，上面第 69 行的 "732.3 MB（疑似 runtime 并发分配/泄漏）" 已查明：**是
`rknn_dup_context`（dup=1）造成的，不是模型也不是泄漏。** 同一 12 s / 120 帧，dup=0 时 pool 增量只有
177.4 MB；`bench_rknn mem` 纯 NPU 口径下 dup=1 是 113.6 MB、dup=0 是 143.4 MB。

### 纯 PTQ INT8 实测（全量 654 图 + 板端）

| 指标 | 阈值 | 纯 PTQ INT8 | FP16（对照） |
| --- | ---: | ---: | ---: |
| δ1（median 对齐，654 图） | ≥0.78 | **0.8377** | 0.8386 |
| AbsRel（median 对齐） | ≤16% | **13.03%** | 12.81% |
| δ1 / AbsRel（log-LS 对齐） | — | 0.8615 / 12.24% | 0.8669 / 11.96% |
| 单 context p50 / p95（core 0，100 runs） | p95 ≤250 ms | **158.1 / 158.2 ms** | 360.3 / 360.5 ms |
| 2+2 并发 10 fps：实际 fps / 丢帧 / e2e p95 | 10 fps、p95 ≤250 ms | **9.94–9.95 / 0 / 202.3–223.4 ms** | 4.94 / 59% / 810.0 ms |
| 纯 NPU 内存（`bench_rknn mem`，dup=1） | ≤256 MB | **113.6 MB** | — |
| 权重 / 内部内存 | — | 22.24 / 23.59 MB | 44.21 / 122.68 MB |

**四项全部达标，且相对 FP16 提速 2.28×、权重重一半。** 精度代价只有 δ1 −0.09 点 / AbsRel +0.22 点，
在 654 图上属噪声量级。

### 三档部署推荐

| 档位 | 配置 | δ1 / AbsRel | 延迟 / 吞吐 | 内存 | 适用 |
| --- | --- | --- | --- | --- | --- |
| **实时档（推荐）** | m-depth 768 纯 PTQ INT8，2+2 并发，seg `0,0` / depth `1,2`，`rknn_dup_context` 关闭 | 0.8377 / 13.03% | 单帧 p50 158.1 ms；10 fps 下 e2e p95 202.3–223.4 ms，0 丢帧 | 纯 NPU 143.4 MB（dup=0）/ 113.6 MB（dup=1） | 主推。**m-depth 可以直接替掉实时路径的 n-depth**（n-depth FP16 是 δ1 0.781 / AbsRel 15.7% / p95 144 ms，m-depth INT8 精度高 5.7 点，e2e 只慢约 58 ms） |
| 准实时档 | 同上，1+1 并发 | 同上 | 单帧 158 ms，5.69 fps（1+1 下 e2e p95 769.7 ms、丢 49%，**不满足 10 fps**） | 91.7 MB（pool 口径） | 只在帧率需求 <6 fps 时用；10 fps 必须 2+2 |
| 离线高精度档 | 纯 INT8 + flip-TTA | **0.8417 / 12.83%** | 2× 单帧（约 316 ms） | 同上 | 建图、回环校正等离线场景。TTA 只换 +0.40 点 δ1，实时不划算 |

### 已排除的路线（都有实测，不必重走）

| 路线 | 结论 | 依据 |
| --- | --- | --- |
| 加大校准集 / 换校准算法 | **不敏感**，32 图足够 | normal×128 只 +0.04 点 δ1 且构建时间 311→1137.7 s；kl×32 是 +0.21 点 δ1 / −0.26 点 AbsRel，代价是同样更长的构建 |
| 手工混合精度（FP16 白名单） | **双否**：精度换不到（head 段与纯 INT8 持平）、延迟全部变慢 | 五档 +7.9%～+22.5%；覆盖 Resize/注意力/Clip 的三档 δ1 崩到 0.6775。致害张量锁定为 2 个 SDPA Q·Kᵀ MatMul，其余回退是逐位零影响的空操作 |
| QAT / 微调 | **不做** | 单图训练步 8.1–31.4 s → 一轮 107–416 min；`format=rknn` 被 exporter 拒绝；modelopt 与 onnx 版本冲突 |
| FP16 全量化 | 慢 2.28×、内存 5.2× | p95 360.5 ms、内部内存 122.68 MB |

### 下一步（如需继续压延迟）

纯 INT8 单帧 158.1 ms 已接近单核 INT8 稠密算力下界（约 133 ms），**INT8 路线只剩约 19% 余量，
不会有第二个 2×**。若要更快，只能走 3+3 并发（历史 FP16 口径 16.5 fps）或多核并行分配，
这不是量化能解决的问题。若要更高精度，只能换更大模型或升级硬件。

---

## 追加：20 Hz 档位（2026-12-22 下午，实测）

用户追问能否到 20 Hz。**能，但只有独占 NPU 时**，且必须接受排队延迟。

| 档位 | 配置 | 实测 | 内存 | 说明 |
| --- | --- | --- | --- | --- |
| **20 Hz 档（独占）** | m-depth INT8，4 context **AUTO**，dup=0，不与 seg 共存 | **19.12 fps / 584 帧 / 掉 16（2.7%）**；e2e p95 **618 ms**；NPU 47 °C 无降频 | 213 MB | 这是 m-depth 的吞吐上限（3 核饱和于 x4）。**p95 是排队延迟**，run p95 仍 241 ms |
| 20 Hz 档（换模型） | YOLO26n-depth FP16，3 context AUTO | **19.82 fps / 零丢帧 / e2e p95 176 ms** | 140 MB | 精度 δ1 0.7813 / AbsRel 15.72%，比 m-depth 低 5.7 点，距本文件 0.78 验收线仅差 0.0013 |
| 20 Hz + seg（**不可行**） | seg×1 + depth×4 @20 Hz | 12.66 fps、掉 65 帧 | 248 MB | 任何 seg + m-depth 组合天花板 12.6–14.5 fps |

### 吞吐曲线（m-depth INT8 单模型，AUTO，`--fps 0`）

| context | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- |
| fps | 6.36 | 12.42 | 17.33 | **19.05** | 19.60 | 19.69 |
| run p95 ms | 158 | 164 | 171 | 241 | 311 | 369 |

3 核的串行上界是 3×6.36 = 19.1 fps，x4 已贴住（99.7%）；x5/x6 只把 p95 翻倍、内存涨到 267/319 MB。

### 算力缺口

m-depth 单帧 158 ms × 20 = 3160 ms/s，seg 约 45 ms × 20 = 900 ms/s，合计 **4060 ms/s**；
RK3588 三核供给 **3000 ms/s**，**缺 35%**。补不了：量化路线已于上文排除，逐层剖析显示
ConvExSwish 占 71.5% 且 NPU 利用率 99.9%，Resize 5 层 18.7 ms 是 0 MAC 纯搬运但转 FP16 会崩精度。

### 两个更正

1. **core mask**：`0,0,0` 这类重复核号用 `|=` 合成后等于单核，实测 7.15 fps（vs `0,1,2` 的 17.10、
   `AUTO` 的 17.64）。多 context 一律用 `AUTO`。2+2 里 seg `0,0` / depth `1,2` 仍有效（两模型分核）。
2. **上一节「3+3 并发」的建议**：已被本节的 x4 饱和数据取代——3 核在 4 context 就到顶，
   3+3 不会有更多吞吐。

原始 JSON：`results/raw/int8_alt/hz20/`（24 个 JSON，加 3 个非 JSON：逐层剖析表与复跑日志；旧报告已清理，保留原始数据）。
