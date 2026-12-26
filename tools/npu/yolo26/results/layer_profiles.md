# YOLO26 感知模型逐层 profile（RK3588 / RKNN 2.3.2）

日期：2026-12-23。用途：解释 `YOLO26n-seg` FP16 与 `YOLO26m-depth` 纯 PTQ INT8 的
CPU/NPU 算子落点，以及「2 ctx/core 对 seg 提升 +30%、对 m-depth 只提升 +2%」的原因；
为 10Hz 双模型调度与 Roofline/预算分析提供证据（见 `.scratch/robot-webrtc/research/perception-10hz-budget.md`）；文中 20 Hz 段落是历史分析。

## 结论摘要

- **seg FP16**：总 CPU 约 **14.1 ms**（InputOperator 10.8 ms + OutputOperator 3.3 ms），
  NPU 约 **48.6 ms**，总时间约 62.75 ms。CPU 开销集中在 `rknn_run` 进出的两个边界算子；
  2 ctx/core 时一个 context 的 CPU 段可以和另一个 context 的 NPU 执行重叠，实测 1→2 ctx
  从 16.6→21.7 fps（+30%）。
- **m-depth INT8**：总 CPU 约 **19.8 ms**（Resize 17.6 ms + OutputOperator 1.7 ms + Exp 0.4 ms），
  NPU 约 **146.3 ms**，总时间约 166.1 ms。CPU 大头是 3 个 **linear Resize** 回退 CPU；
  2 ctx/core 只多约 2%，说明这笔 Resize 没有像 seg 的 InputOperator 那样被第二个 context 隐藏。
- **INT8 只量化权重/激活，不改变 Resize 的算子落点**：m-depth 的 5 个 Resize 中，
  2 个 `nearest` 在 NPU（0.20 / 0.61 ms），3 个 `linear + align_corners` 在 CPU
  （2.94 / 11.70 / 3.00 ms，合计 17.64 ms）。seg 的 4 个 Resize 全是 `nearest`，全部在 NPU。
- **seg 的 10.8 ms InputOperator 是 FP16-native 模型吃 UINT8/NHWC/pass_through=0 的 CPU 转换**；
  m-depth INT8 吃原生 UINT8，InputOperator 只有 2 µs。seg 换 INT8 若过 AP50 ≥56.07，
  不只是 NPU 更快，还可能直接省掉这 ~10.8 ms。
- seg 的 3.3 ms OutputOperator 主要来自 output1（prototypes）的 NHWC 输出；可试
  `RKNN_QUERY_NATIVE_OUTPUT_ATTR` 原生布局 + 后处理适配，是否省掉这笔 CPU 转换待测。

## 采集方法

板端 `rk3588`（cat@192.168.188.6），librknnrt **2.3.2**（driver 0.9.8），NPU 1 GHz，
CPU governor performance，**DDR 528 MHz（未锁频）**，温度约 31–32 °C。单 context、单次推理
（`--runs 1 --warmup 1`），`RKNN_LOG_LEVEL=4` 打印逐层 profile；日志里取最后一次推理块。

```bash
# seg FP16 640，core0
RKNN_LOG_LEVEL=4 ./bench_rknn single --model models/yolo26n-seg-rk3588.rknn \
  --core 0 --runs 1 --warmup 1 > /tmp/seg_layer.log 2>&1
# m-depth 纯 PTQ INT8 768，core1
RKNN_LOG_LEVEL=4 ./bench_rknn single --model models/q/m_int8_normal_channel_w8a8.rknn \
  --core 1 --runs 1 --warmup 1 > /tmp/depth_layer.log 2>&1

# 解析成 CSV（本仓库脚本）
python3 tools/npu/yolo26/parse_rknn_profile.py seg_layer.log --prefix seg_fp16
python3 tools/npu/yolo26/parse_rknn_profile.py depth_layer.log --prefix mdepth_int8
```

> 注意：`RKNN_LOG_LEVEL=4` 的逐层计时是单次推理、带日志开销的数字，适合看**相对占比和算子落点**，
> 不适合当最终延迟验收；正式数字仍以 `bench_rknn` 的 `zero_copy_run_ms` / `e2e_ms` 为准。
> 另外本次 DDR 是默认 528 MHz；参考项目说锁到 1848 MHz 会再快约 7%，正式复测应锁频。

## 算子图

**阶段级图**（每个 `/model.N` 折叠成一个节点，节点内是该阶段的 CPU/NPU 时间；红色=有 CPU 耗时，
蓝色=纯 NPU；`model.other` 是 Input/Output）：

![m-depth INT8 阶段级算子图](raw/layer_profiles/mdepth_int8_stage_graph.png)

- m-depth：`model.23` 是 depth head，**CPU 18.0 ms / NPU 27.3 ms**，其中 Resize CPU 17.6 ms；
  其余 0–22 阶段几乎全是 NPU。图：`raw/layer_profiles/mdepth_int8_stage_graph.{svg,png,dot}`
- seg：`model.23` 是 seg head，CPU 0 / NPU 18.0 ms；CPU 14.1 ms 在 `model.other`（Input/Output）。
  图：`raw/layer_profiles/seg_fp16_stage_graph.{svg,png,dot}`

![seg FP16 阶段级算子图](raw/layer_profiles/seg_fp16_stage_graph.png)

> **seg 不是只有一个分支**：stage 图把 `/model.23` 下 65 层折叠成一个节点，所以看起来只有一个
> `model.23`。实际 seg 有 3 个检测尺度分支 + 1 个 proto 分支：3 个尺度分支通过
> `Concat_4` 合成 `output0`（`[1,116,8400]`，4 box + 80 class + 32 mask coeffs；8400 =
> 80² + 40² + 20²），proto 分支输出 `output1`（`[1,32,160,160]`）。后处理在 CPU 用
> `output0` 的 32 个 mask coeffs 与 `output1` 的 prototypes 做矩阵乘得到 mask；prototypes
> 不合并进 `output0` 是设计选择（合并会变成 8400×160×160 的巨张量）。m-depth 只有 1 个
> `output0`，它的多尺度分支在 head 内通过 Resize/ConvTranspose/Concat 融成一张深度图。
> 逐算子图里可以看到 seg 的两条输出路径：`Concat_4 → output0` 与 `proto/cv3/act/Mul → output1`。

**完整逐算子图**（360 / 416 个 ONNX 节点，按 RKNN 的 NPU/CPU 落点着色；节点多、图很高，
适合用 SVG 放大看）：

- m-depth：`raw/layer_profiles/mdepth_int8_op_graph.{svg,png,dot}`
- seg：`raw/layer_profiles/seg_fp16_op_graph.{svg,png,dot}`

生成脚本：`tools/npu/yolo26/make_op_graph.py`（逐算子）、`tools/npu/yolo26/make_stage_graph.py`（阶段级）。

## Roofline 现状

已有的一阶 roofline 结论（旧 effort 文档已清理，关键数字保留如下）：

- RK3588 6 TOPS 是 **3 核合计**；单核 INT8 2 TOPS / FP16 1 TFLOPS（FP16 为按 1/2 推算，未独立验证）。
- DDR 理论 34.1 GB/s，板端实测持续 21.1 GB/s（系统级、2 线程、3×192 MB footprint）。
- m-depth ONNX：67.03 GMAC = 134.1 GFLOPs；单核 FP16 下界 134.1 ms（实测 358.4 ms，2.67×），
  单核 INT8 下界 67.1 ms（实测 158.1 ms，2.36×）；DRAM 全流量下界 84.7 ms。
- ridge 点 FP16 29.3 OP/B、INT8 58.6 OP/B；MAC 前 15 大层强度 191–1024 OP/B → 逐层 compute-bound。
- 效率：n-depth / m-depth 约 35–37% 单核 FP16 峰值，说明是系统性开销（小算子/Resize/启动开销），
  不是带宽或某一层的问题。

但**不算充分**，至少缺：

1. 单核 INT8 峰值口径不一致：`07-edge-inference-mapping.md` 写单核 2 TOPS（下界 67.1 ms），
   `experiment-log.md` 写单核 1 TOPS（下界 133 ms、实测 158.1 ms 只差 19%）。按 6 TOPS / 3 核应取
   2 TOPS，但需要微基准确认；这个口径直接决定“还剩多少空间”。
2. 没有逐层 roofline：现有 CSV 有每层时间，ONNX 有 MAC，但没把两者按 RKNN fused op 对齐，
   也没有每层实际 bytes/s、achieved FLOPs/s。
3. 带宽 21.1 GB/s 是系统级测的，不是 NPU 在推理负载下的可达带宽；DDR 528/1848 MHz 也没分开算。
4. CPU 侧算子（InputOperator、linear Resize、OutputOperator）不在 NPU roofline 里，需要单独
   的 CPU 时间预算；本文件已经给出这部分数据。
5. 没有可视化算子图（本次已补，见上）。

## 逐层数据

### seg FP16 640 按算子汇总

| OpType | CallNumber | CPUTime_us | GPUTime_us | NPUTime_us | TotalTime_us | TimeRatio_pct |
|---|---|---|---|---|---|---|
| ConvExSwish | 99 | 0 | 0 | 32971 | 32971 | 52.54 |
| InputOperator | 1 | 10809 | 0 | 0 | 10809 | 17.23 |
| Concat | 24 | 0 | 0 | 4520 | 4520 | 7.2 |
| OutputOperator | 2 | 3327 | 0 | 0 | 3327 | 5.3 |
| exSDPAttention | 2 | 0 | 0 | 2210 | 2210 | 3.52 |
| Add | 20 | 0 | 0 | 1907 | 1907 | 3.04 |
| Reshape | 15 | 0 | 0 | 1737 | 1737 | 2.77 |
| Conv | 14 | 0 | 0 | 1311 | 1311 | 2.09 |
| Split | 12 | 0 | 0 | 1156 | 1156 | 1.84 |
| ConvTranspose | 1 | 0 | 0 | 936 | 936 | 1.49 |
| Resize | 4 | 0 | 0 | 669 | 669 | 1.07 |
| Sigmoid | 1 | 0 | 0 | 396 | 396 | 0.63 |
| ConvAdd | 4 | 0 | 0 | 281 | 281 | 0.45 |
| Mul | 2 | 0 | 0 | 210 | 210 | 0.33 |
| Sub | 2 | 0 | 0 | 173 | 173 | 0.28 |
| MaxPool | 3 | 0 | 0 | 137 | 137 | 0.22 |

### seg FP16 640 单层 Top 20（按 Time_us）

| ID | OpType | DataType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|---|
| 1 | InputOperator | FLOAT16 | CPU | \ | (1,3,640,640) | 10809 | InputOperator:images |
| 186 | OutputOperator | FLOAT16 | CPU | (1,32,160,160) | \ | 3291 | OutputOperator:output1 |
| 184 | ConvExSwish | FLOAT16 | NPU | (1,64,160,160),(64,64,3,3),(64) | (1,64,160,160) | 2930 | Conv:/model.23/proto/cv2/conv/Conv |
| 2 | ConvExSwish | FLOAT16 | NPU | (1,3,640,640),(16,3,3,3),(16) | (1,16,320,320) | 2025 | Conv:/model.0/conv/Conv |
| 10 | ConvExSwish | FLOAT16 | NPU | (1,48,160,160),(64,48,1,1),(64) | (1,64,160,160) | 1808 | Conv:/model.2/cv2/conv/Conv |
| 3 | ConvExSwish | FLOAT16 | NPU | (1,16,320,320),(32,16,3,3),(32) | (1,32,160,160) | 1147 | Conv:/model.1/conv/Conv |
| 158 | exSDPAttention | FLOAT16 | NPU | (2,32,1,400),(2,32,1,400),... | (2,64,1,400) | 1128 | exSDPAttention:/model.22/m.0/m.0.1/attn/MatMul_1#1_2sdpa |
| 185 | ConvExSwish | FLOAT16 | NPU | (1,64,160,160),(32,64,1,1),(32) | (1,32,160,160) | 1093 | Conv:/model.23/proto/cv3/conv/Conv |
| 63 | exSDPAttention | FLOAT16 | NPU | (2,32,1,400),(2,32,1,400),... | (2,64,1,400) | 1082 | exSDPAttention:/model.10/m/m.0/attn/MatMul_1#1_2sdpa |
| 11 | ConvExSwish | FLOAT16 | NPU | (1,64,160,160),(64,64,3,3),(64) | (1,64,80,80) | 1030 | Conv:/model.3/conv/Conv |
| 19 | ConvExSwish | FLOAT16 | NPU | (1,128,80,80),(128,128,3,3),(128) | (1,128,40,40) | 960 | Conv:/model.5/conv/Conv |
| 4 | ConvExSwish | FLOAT16 | NPU | (1,32,160,160),(32,32,1,1),(32) | (1,32,160,160) | 954 | Conv:/model.2/cv1/conv/Conv |
| 18 | ConvExSwish | FLOAT16 | NPU | (1,96,80,80),(128,96,1,1),(128) | (1,128,80,80) | 946 | Conv:/model.4/cv2/conv/Conv |
| 183 | ConvTranspose | FLOAT16 | NPU | (1,64,80,80),(64,64,2,2),(64) | (1,64,160,160) | 936 | ConvTranspose:/model.23/proto/upsample/ConvTranspose |
| 205 | Reshape | FLOAT16 | NPU | (1,116,105,80),(3) | (1,116,8400) | 933 | Reshape:output0-rs |
| 204 | Concat | FLOAT16 | NPU | (1,4,105,80),(1,80,105,80),... | (1,116,105,80) | 817 | Concat:/model.23/Concat_4 |
| 89 | ConvExSwish | FLOAT16 | NPU | (1,256,80,80),(64,256,1,1),(64) | (1,64,80,80) | 775 | Conv:/model.16/cv1/conv/Conv |
| 117 | ConvExSwish | FLOAT16 | NPU | (1,80,80,80),(1,80,3,3),(80) | (1,80,80,80) | 760 | Conv:/model.23/cv3.0/cv3.0.1/cv3.0.1.0/conv/Conv |
| 181 | ConvExSwish | FLOAT16 | NPU | (1,64,80,80),(64,64,3,3),(64) | (1,64,80,80) | 760 | Conv:/model.23/proto/feat_fuse/conv/Conv |
| 182 | ConvExSwish | FLOAT16 | NPU | (1,64,80,80),(64,64,3,3),(64) | (1,64,80,80) | 760 | Conv:/model.23/proto/cv1/conv/Conv |

### seg FP16 640 Resize 层

| ID | OpType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|
| 71 | Resize | NPU | (1,256,20,20),(1),(4) | (1,256,40,40) | 117 | Resize:/model.11/Resize |
| 87 | Resize | NPU | (1,128,40,40),(1),(4) | (1,128,80,80) | 250 | Resize:/model.14/Resize |
| 150 | Resize | NPU | (1,64,40,40),(1),(4) | (1,64,80,80) | 154 | Resize:/model.23/proto/Resize |
| 179 | Resize | NPU | (1,64,20,20),(1),(4) | (1,64,80,80) | 148 | Resize:/model.23/proto/Resize_1 |

### seg FP16 640 Input/Output 层

| ID | OpType | DataType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|---|
| 1 | InputOperator | FLOAT16 | CPU | \ | (1,3,640,640) | 10809 | InputOperator:images |
| 186 | OutputOperator | FLOAT16 | CPU | (1,32,160,160) | \ | 3291 | OutputOperator:output1 |
| 206 | OutputOperator | FLOAT16 | CPU | (1,116,8400) | \ | 36 | OutputOperator:output0 |

### m-depth INT8 768 按算子汇总

| OpType | CallNumber | CPUTime_us | GPUTime_us | NPUTime_us | TotalTime_us | TimeRatio_pct |
|---|---|---|---|---|---|---|
| ConvExSwish | 88 | 0 | 0 | 117613 | 117613 | 70.81 |
| Resize | 5 | 17638 | 0 | 813 | 18451 | 11.11 |
| exSDPAttention | 2 | 0 | 0 | 9702 | 9702 | 5.84 |
| Concat | 21 | 0 | 0 | 8054 | 8054 | 4.85 |
| Add | 21 | 0 | 0 | 3611 | 3611 | 2.17 |
| ConvTranspose | 1 | 0 | 0 | 2489 | 2489 | 1.5 |
| Split | 11 | 0 | 0 | 1901 | 1901 | 1.14 |
| OutputOperator | 1 | 1738 | 0 | 0 | 1738 | 1.05 |
| Conv | 5 | 0 | 0 | 670 | 670 | 0.4 |
| ConvAdd | 4 | 0 | 0 | 565 | 565 | 0.34 |
| ConvClip | 1 | 0 | 0 | 427 | 427 | 0.26 |
| Exp | 1 | 390 | 0 | 0 | 390 | 0.23 |
| MaxPool | 3 | 0 | 0 | 315 | 315 | 0.19 |
| Reshape | 6 | 0 | 0 | 168 | 168 | 0.1 |
| InputOperator | 1 | 2 | 0 | 0 | 2 | 0.0 |

### m-depth INT8 768 单层 Top 20（按 Time_us）

| ID | OpType | DataType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|---|
| 33 | ConvExSwish | INT8 | NPU | (1,512,96,96),(512,512,3,3),(512) | (1,512,48,48) | 16127 | Conv:/model.5/conv/Conv |
| 160 | Resize | INT8 | CPU | (1,256,48,48),(1),(4) | (1,256,96,96) | 11698 | Resize:/model.23/Resize_1 |
| 18 | ConvExSwish | INT8 | NPU | (1,256,192,192),(256,256,3,3),(256) | (1,256,96,96) | 8246 | Conv:/model.3/conv/Conv |
| 162 | ConvExSwish | INT8 | NPU | (1,256,96,96),(256,256,3,3),(256) | (1,256,96,96) | 5916 | Conv:/model.23/refine.0/refine.0.0/conv/Conv |
| 163 | ConvExSwish | INT8 | NPU | (1,256,96,96),(256,256,3,3),(256) | (1,256,96,96) | 5903 | Conv:/model.23/refine.0/refine.0.1/conv/Conv |
| 17 | ConvExSwish | INT8 | NPU | (1,192,192,192),(256,192,1,1),(256) | (1,256,192,192) | 5467 | Conv:/model.2/cv2/conv/Conv |
| 134 | ConvExSwish | INT8 | NPU | (1,512,48,48),(512,512,3,3),(512) | (1,512,24,24) | 5204 | Conv:/model.20/conv/Conv |
| 48 | ConvExSwish | INT8 | NPU | (1,512,48,48),(512,512,3,3),(512) | (1,512,24,24) | 5203 | Conv:/model.7/conv/Conv |
| 2 | ConvExSwish | UINT8 | NPU | (1,3,768,768),(64,3,3,3),(64) | (1,64,384,384) | 5010 | Conv:/model.0/conv/Conv |
| 147 | exSDPAttention | INT8 | NPU | (4,32,1,576),(4,32,1,576),... | (4,64,1,576) | 4852 | exSDPAttention:/model.22/m.0/m.0.1/attn/MatMul_1#1_2sdpa |
| 77 | exSDPAttention | INT8 | NPU | (4,32,1,576),(4,32,1,576),... | (4,64,1,576) | 4850 | exSDPAttention:/model.10/m/m.0/attn/MatMul_1#1_2sdpa |
| 3 | ConvExSwish | INT8 | NPU | (1,64,384,384),(128,64,3,3),(128) | (1,128,192,192) | 3698 | Conv:/model.1/conv/Conv |
| 103 | ConvExSwish | INT8 | NPU | (1,1024,96,96),(256,1024,1,1),(256) | (1,256,96,96) | 3461 | Conv:/model.16/cv1/conv/Conv |
| 166 | ConvExSwish | INT8 | NPU | (1,128,192,192),(64,128,3,3),(64) | (1,64,192,192) | 3256 | Conv:/model.23/head/head.2/conv/Conv |
| 164 | ConvExSwish | INT8 | NPU | (1,256,96,96),(128,256,3,3),(128) | (1,128,96,96) | 3207 | Conv:/model.23/head/head.0/conv/Conv |
| 170 | Resize | INT8 | CPU | (1,1,192,192),(1),(4) | (1,1,768,768) | 3002 | Resize:/model.23/Resize_2 |
| 156 | Resize | INT8 | CPU | (1,256,24,24),(1),(4) | (1,256,48,48) | 2938 | Resize:/model.23/Resize |
| 32 | ConvExSwish | INT8 | NPU | (1,384,96,96),(512,384,1,1),(512) | (1,512,96,96) | 2818 | Conv:/model.4/cv2/conv/Conv |
| 4 | ConvExSwish | INT8 | NPU | (1,128,192,192),(128,128,1,1),(128) | (1,128,192,192) | 2774 | Conv:/model.2/cv1/conv/Conv |
| 165 | ConvTranspose | INT8 | NPU | (1,128,96,96),(128,128,2,2),(128) | (1,128,192,192) | 2489 | ConvTranspose:/model.23/head/head.1/ConvTranspose |

### m-depth INT8 768 Resize 层

| ID | OpType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|
| 85 | Resize | NPU | (1,512,24,24),(1),(4) | (1,512,48,48) | 203 | Resize:/model.11/Resize |
| 101 | Resize | NPU | (1,512,48,48),(1),(4) | (1,512,96,96) | 610 | Resize:/model.14/Resize |
| 156 | Resize | CPU | (1,256,24,24),(1),(4) | (1,256,48,48) | 2938 | Resize:/model.23/Resize |
| 160 | Resize | CPU | (1,256,48,48),(1),(4) | (1,256,96,96) | 11698 | Resize:/model.23/Resize_1 |
| 170 | Resize | CPU | (1,1,192,192),(1),(4) | (1,1,768,768) | 3002 | Resize:/model.23/Resize_2 |

### m-depth INT8 768 Input/Output 层

| ID | OpType | DataType | Target | InputShape | OutputShape | Time_us | FullName |
|---|---|---|---|---|---|---|---|
| 1 | InputOperator | UINT8 | CPU | \ | (1,3,768,768) | 2 | InputOperator:images |
| 171 | OutputOperator | INT8 | CPU | (1,1,768,768) | \ | 1738 | OutputOperator:output0 |


## Resize 为什么在 CPU

用 `onnx` 看 ONNX 里 Resize 节点的属性（`/home/yang/rknn232/weights/`）：

| 模型 | 节点 | mode | coordinate_transformation_mode | 落点 |
|---|---|---|---|---|
| seg FP16 | `/model.11/Resize`、`/model.14/Resize`、`/model.23/proto/Resize*` | nearest | asymmetric | NPU |
| m-depth INT8 | `/model.11/Resize`、`/model.14/Resize` | nearest | asymmetric | NPU |
| m-depth INT8 | `/model.23/Resize`、`/model.23/Resize_1`、`/model.23/Resize_2` | **linear** | **align_corners** | **CPU** |

- INT8 量化的是 Conv/MatMul 的权重和激活，**不改变算子在 NPU/CPU 的分配**。Resize 没有 MAC，
  是纯数据搬运/插值算子；它的耗时来自元素搬运和 CPU 插值实现，不随 INT8 权重变小而消失。
- 这块板 + RKNN 2.3.2 上，`nearest` Resize 能走 NPU；`linear + align_corners` 的 Resize 回退 CPU。
  m-depth 的 depth head 恰好用了 3 个 linear Resize（`model.23`），所以 INT8 后仍有 17.6 ms CPU。
- 最大的一笔是 `/model.23/Resize_1`：`(1,256,48,48) → (1,256,96,96)`，11.70 ms；
  其次是 `/model.23/Resize_2`：`(1,1,192,192) → (1,1,768,768)`，3.00 ms；
  `/model.23/Resize`：`(1,256,24,24) → (1,256,48,48)`，2.94 ms。
- `n-depth` 的 ONNX 也是同样的 3 个 linear Resize；如果只换 n-depth，Resize 的 CPU 成本结构不变，
  仍需在 04 的输入分辨率/Pareto 里一起算。

可能的处理方向（都需精度/延迟实测，不能直接改）：

1. depth head 的 3 个 `linear` Resize 改 `nearest`（或换 RKNN 支持的插值参数）：可能把 Resize 放回 NPU，
   但会改变深度图的插值质量，必须过 04 的精度门槛。
2. 用 `ConvTranspose` 替换 linear Resize：模型里 head 已经有一个 ConvTranspose（2.49 ms NPU）；
   会增加参数/MAC，精度与延迟都要重测。
3. 降 depth 输入分辨率（768→640/512）：Resize 的搬运量随特征图尺寸下降，04 本来就要测三档输入。
4. 检查 RKNN 2.3.2 对 `linear`/`align_corners` 的支持是否有其他导出方式（如 `align_corners=False`、
   半像素模式）；需要单独转换实验，不要假设。
5. 如果模型不能改，就接受这 17.6 ms CPU；目前看它不能被 2 ctx/core 隐藏（+2%），只能靠模型/分辨率解决。

## 对双模型调度与 10Hz 预算的启示（20 Hz 分析为历史，当前验收为 10 Hz 同帧）

- 2 ctx/core 的收益 ≈ **可被第二个 context 隐藏的 CPU 临界路径开销占比**，不是 NPU 算力增加。
  seg 的 CPU 开销在 Input/Output 边界（约 14 ms / 59 ms ≈ 24%），所以 +30%；
  m-depth 的 CPU 大头在中间的 Resize（17.6 ms / 166 ms ≈ 10.6%），2 ctx/core 只 +2%。
- 对 m-depth，**1 ctx/core 已经接近 2 核上限**（单模型 x2 AUTO 12.42 fps；x3 绑 `0,1` 12.75 fps），
  2 ctx/core 只多约 2%，却多约 106 MB RSS（4 dep ctx vs 2 dep ctx，双模型实测 325 vs 219 MB）。
- 对 seg，2 ctx/core 是必要的（1 ctx 16.6 fps → 2 ctx 21.7 fps），20Hz 时单核已用约 92%；
  如果 seg INT8 去掉 10.8 ms InputOperator，单核占用和 ctx 需求都可能下降，01 要测。
- 如果 dep 也要 20Hz，加 context 没用：2 核上限约 12.7 fps；必须换 n-depth INT8 或接受 dep 降频。
  同时 n-depth 也有同样的 linear Resize CPU 成本，20Hz 的可行性要把这 17.6 ms 算进去。

## 文件

- 原始日志：
  - `results/raw/layer_profiles/seg_fp16_single_core0_rknn232.log`
  - `results/raw/layer_profiles/mdepth_int8_single_core1_rknn232.log`
- 解析结果（完整逐层，不止 Top 20）：
  - `results/raw/layer_profiles/seg_fp16_ops.csv` / `seg_fp16_layers.csv`（206 层）
  - `results/raw/layer_profiles/mdepth_int8_ops.csv` / `mdepth_int8_layers.csv`（171 层）
- 解析脚本：`tools/npu/yolo26/parse_rknn_profile.py`
- 算子图：`results/raw/layer_profiles/*_op_graph.{dot,svg,png}`（逐算子）与
  `results/raw/layer_profiles/*_stage_graph.{dot,svg,png}`（阶段级）
