# RK3588 NPU Roofline / 10 Hz 预算

生成日期：2026-12-23。数据源：`tools/npu/yolo26/results/raw/layer_profiles/` 的
`seg_fp16_layers.csv` 与 `mdepth_int8_layers.csv`（RKNN_LOG_LEVEL=4 单次 profile）。
生成脚本：`tools/npu/yolo26/make_roofline.py`。

## 假设

- 单核名义峰值：FP16 1 TFLOPS、INT8 2 TOPS（由 6 TOPS / 3 核推算，未独立微基准）。
- DDR 理论 34.1 GB/s；板端实测持续 21.1 GB/s（系统级，2 线程、3×192 MB footprint）。
- 逐层 MACs 由 `MacUsage(%)` 与单核峰值反推；内存流量用 `RW(KB)`；逐层时间取单次
  profile（带日志开销，适合作落点与相对占比，不作最终延迟验收）。
- 整模型点用 benchmark p50（seg FP16 59.0 ms、m-depth INT8 158.1 ms）。

## 文件

| 文件 | 说明 |
|---|---|
| `npu_roofline.png` / `.svg` | 双面板 NPU Roofline：seg FP16 640、m-depth INT8 768；计算/带宽屋顶、逐层点、整模型点 |
| `perception_budget.png` / `.svg` | 10 Hz 端到端预算（采集 SOF→`av-perception` 发布，100 ms）与 RGA 串行/并行对比 |
| `npu_roofline_layers.csv` | 逐层 AI/achieved/时间/MAC/字节 |
| `summary.json` | 整模型汇总与假设 |

## 当前结论

- seg FP16 640：9.53 GFLOPs，AI 146.8 FLOP/B，161.5 GOP/s（单核 FP16 屋顶 16.1%），
  profile NPU 48.6 ms + CPU 14.1 ms。
- m-depth INT8 768：130.42 GFLOPs，AI 852.7 FLOP/B，824.9 GOP/s（单核 INT8 屋顶 41.2%），
  profile NPU 146.3 ms + CPU 19.8 ms。
- 逐层点几乎全部 compute-bound；整模型效率低来自小算子、CPU 边界算子、Resize 与调度开销，
  不是带宽。10 Hz 必须按实测 context/core 布局计算，不能用 6 TOPS 标称值外推。
- 当前 seg 用默认 640×640 letterbox、dep 用默认 768×768 stretch，各自独立 RGA/DMA-BUF；
  两路 RGA 可并行（目标 max≈2.6 ms，串行≈4.7 ms），统一输入暂缓，优先保 dep 精度。
- **10 Hz 预算**：采集 DQ 16.40 ms、EIS 1.91 ms（lookahead 关闭）、RGA 串行 4.72 ms
  或并行 2.58 ms、seg CPU 后处理预留 4 ms、模型并行段设计预算/诊断 60 ms（p95 60–65 ms，上限 70 ms，非独立门槛）、
  3D 后处理 2.34 ms、ByteTrack 预留 1 ms、join/发布预留 2 ms；总计约 90–92 ms，
  余量 8–10 ms。详见下方预算图。

完整分析见 `.scratch/robot-webrtc/research/perception-10hz-budget.md`。
