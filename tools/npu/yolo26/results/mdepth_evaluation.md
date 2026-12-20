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
