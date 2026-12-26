# RK3588 NPU Roofline / 10 Hz 预算

生成日期：2026-12-25（票 19 finalist 回填）。数据源：`tools/npu/yolo26/results/raw/layer_profiles/` 的
`seg_fp16_layers.csv`（2026-12-23 采集）与 `n_depth640x480_int8_layers.csv`（2026-12-25 采集，core 0 单次）。
生成脚本：`tools/npu/yolo26/make_roofline.py`。

## 假设

- 单核名义峰值：FP16 1 TFLOPS、INT8 2 TOPS（由 6 TOPS / 3 核推算，未独立微基准）。
- DDR 理论 34.1 GB/s；板端实测持续 21.1 GB/s（系统级，2 线程、3×192 MB footprint）。
- 逐层 MACs 由 `MacUsage(%)` 与单核峰值反推；内存流量用 `RW(KB)`；逐层时间取单次
  profile（带日志开销，适合作落点与相对占比，不作最终延迟验收）。
- 整模型点用 benchmark p50（seg FP16 640 **59.3 ms**、n-depth INT8 640×480 **39.35 ms**，
  均来自票 19 单 context `bench_rknn single`）。

## 文件

| 文件 | 说明 |
|---|---|
| `npu_roofline.png` / `.svg` | 双面板 NPU Roofline：seg FP16 640、n-depth INT8 640×480；计算/带宽屋顶、逐层点、整模型点 |
| `perception_budget.png` / `.svg` | 10 Hz 端到端预算（采集 SOF→`av-perception` 发布，100 ms）：2+2 AUTO 与 1+1 分核两种实测布局 |
| `npu_roofline_layers.csv` | 逐层 AI/achieved/时间/MAC/字节 |
| `summary.json` | 整模型汇总与假设 |

## 当前结论（2026-12-25）

- seg FP16 640：9.53 GFLOPs，AI 146.8 FLOP/B，160.7 GOP/s（单核 FP16 屋顶 16.1%），
  profile NPU 48.6 ms + CPU 14.1 ms。
- n-depth INT8 640×480：25.57 GFLOPs，AI 884.2 FLOP/B，649.7 GOP/s（单核 INT8 屋顶 32.5%），
  profile NPU 39.7 ms + CPU 11.0 ms。
- 逐层点仍以 compute-bound 为主；整模型效率低来自小算子、CPU 边界算子、Resize 与调度开销，
  不是带宽。10 Hz 必须按实测 context/core 布局计算，不能用 6 TOPS 标称值外推。
- **10 Hz 预算（实测拼装，非联合 p95）**：采集 DQ 16.40 ms + EIS 1.91 ms + 阶段 offer→join p95
  （含 RGA + 两模型 + join，A76 绑核、10 min 长跑、板上无其它 NPU 进程：2+2 AUTO **64.69 ms** / 1+1 分核 **64.26 ms**，
  `perception_board_smoke` f10，6000 帧 0 丢帧）
  + CPU post max(seg 2.99, depth 4.57) = 4.57 ms + 3D 2.34 ms + ByteTrack 预留 1 ms + 发布预留 2 ms
  → **约 92.9 ms**（2+2）/ **约 92.5 ms**（1+1）。**未绑核时 worker 落 A55 会到 stage p95 108 ms**；
  **完整 system 联合 p95 仍未实测**（票 20 联调）。
- 旧版本（2026-12-23）用 m-depth INT8 768 作深度示例（158.1 ms），已替换为票 19 finalist。

完整分析见 `.scratch/robot-webrtc/research/perception-10hz-budget.md`，
生产路径与精度门见 `tools/npu/yolo26/results/ablation/prod_path_gate.md`。