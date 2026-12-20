# YOLO26n 感知模型 RK3588 NPU 工具链与基准

本目录对应实施票 01（RK3588 NPU 工具链升级与感知模型基准），交付官方
`YOLO26n-seg`（640）与 `YOLO26n-depth`（768，metric）FP16 RKNN 模型、
RKNN 2.3.2 转换/运行环境、RGA 直写 RKNN 输入内存验证、板端延迟/吞吐/内存/温升基准、
COCO/NYU 精度评测脚本与基准结论。默认参数已回填给票 19（AV 感知调度与双模型 RKNN 推理）。

## 结论摘要

- 板端 `librknnrt` 与转换环境升级到 **2.3.2**（要求 2.3.2+ 且 <2.5），双模型可加载并输出契约形状。
- 官方双模型（seg 640 + depth 768 FP16）在 RK3588 上单 context `rknn_run` p50：
  seg **59.0 ms**，depth **132.5 ms**（零拷贝 API；标准 API 分别 73.4 / 149.3 ms）。
- 10 fps 双模型并发（seg×2 + depth×2，队列/in-flight 4，AUTO 绑核）端到端 p95 **144.0 ms**，
  0 丢帧，满足 p95 ≤250 ms；4 context 内存 RSS 增量 **111.6 MB**（≤256 MB）。
- 分割精度：COCO val2017 300 图子集 mask mAP50 官方 PyTorch 57.06 vs RKNN FP16 57.01，
  **差距 0.05 个点（≤2，通过）**。
- 深度精度：官方 NYU Depth V2 Eigen val 654 图，单尺度（部署路径）中位对齐
  δ1 **0.782**、AbsRel **15.7%**，**未达到票面 AbsRel ≤10%、δ1 ≥0.85**；
  官方文档的多尺度 + 水平翻转 TTA + log-least-squares 对齐值为 δ1 0.882、AbsRel 10.9%
  （δ1 达标，AbsRel 仍略高于 10%）。详见“精度评测与判定”。
- RGA letterbox 直写 RKNN 输入内存 **可用**：`imfill(0x727272)+improcess` 写
  `rknn_tensor_mem.fd`，灰边 114 精确、NCC 0.9965（seg letterbox）/0.9991（depth stretch），
  源 dma-buf fd 与虚拟地址路径结果一致。
- 旧板端合并 YOLO26 seg+depth FP16 模型（toolkit/runtime 2.3.0）复验：单 context p50 170.7 ms、
  3 context 最高 14.78 fps；**不能在 runtime 2.3.2 上加载（rknn_init=-6）**，仅作升级前对照，
  不作为生产基线。

## 环境与安装路径（2026-12-20）

| 项 | 版本 / 路径 |
|---|---|
| 板端 | LubanCat-5，RK3588 aarch64，Linux 6.1.172，Ubuntu 24.04.5，hostname `lubancat` |
| 板端 runtime | `librknnrt` **2.3.2**（`429f97ae6b@2025-04-09T09:09:27`），RKNPU driver 0.9.8 |
| 板端安装路径 | `/home/cat/.local/lib/librknnrt.so`、`/home/cat/.local/include/rknn_api.h`（无 sudo，user-local；`/usr/local/lib/librknnrt.so` 仍为 2.3.0，未动系统文件） |
| 转换环境 | x86_64 venv `/home/yang/rknn232-venv`：rknn-toolkit2 **2.3.2**、ultralytics 8.4.250、torch 2.4.0+cpu、onnx 1.16.1、onnxruntime 1.19.2、numpy 1.26.4、opencv-python 4.11.0.86 |
| 板端 RGA | librga 2.2.0-1（runtime API 1.10.1_[9]） |
| 权重来源 | Ultralytics assets v8.4.0：`yolo26n-seg.pt`、`yolo26n-depth.pt`（AGPL-3.0） |

说明：`rknn-toolkit-lite2` 2.3.2 的 Python 包硬编码查找 `/usr/lib/librknnrt.so`；
本机无 sudo，板端评测使用本目录的 `rknn_ctypes.py` 直接加载 user-local
`/home/cat/.local/lib/librknnrt.so`，不依赖 lite2，也不改系统目录。正式部署时把 2.3.2 的
`librknnrt.so` 安装到 `/usr/lib` 或 `/usr/local/lib` 并 `ldconfig` 即可。

## 模型与输入输出契约

模型文件位于 `models/`（`*.rknn` 与 Ultralytics 导出的 `*.metadata.yaml`），导出脚本见
`export_yolo26_rknn.py`（固定 `target_platform=rk3588`、`quantize=16`）。

| 模型 | 文件 / 大小 | 预处理 | 输入 | 输出 |
|---|---|---|---|---|
| YOLO26n-seg | `models/yolo26n-seg-rk3588.rknn`，8,280,994 B | **letterbox** 640，灰边 114，RGB | UINT8 NHWC `[1,640,640,3]`（native attr 为 FP16，绑定前改为 UINT8、`pass_through=0`，normalize 由 runtime/NPU 做） | `detections [1,116,8400]` FP16；`prototypes` native NHWC `[1,160,160,32]` FP16（标准 API 返回 NCHW `[1,32,160,160]`） |
| YOLO26n-depth | `models/yolo26n-depth-rk3588.rknn`，12,621,496 B | **stretch** 到 768×768（`DepthPredictor.scale_fill=True`，不是 letterbox），RGB | UINT8 NHWC `[1,768,768,3]`（同上 UINT8/pass_through=0） | `depth` native NHWC `[1,768,768,1]` FP16（标准 API 为 NCHW `[1,1,768,768]`） |

注意：
- seg `detections` 的 native 输出有行对齐填充：`NATIVE_OUTPUT size_with_stride=2,016,000 B`
  = 120×8400×2B（116 行有效 + 4 行填充）。用 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 绑定
  `size_with_stride=1,948,800` 时 runtime 也只在 1,948,800 B 内写，但为明确无溢出风险，
  建议绑定 native attr 并只读取前 116×8400 个 FP16 值；标准 API `rknn_outputs_get(want_float=1)`
  返回的 float32 与 ONNX FP32 输出对齐（seg output0 线性最大误差约 0.016、proto 0.007）。
- depth 输出是米制（ONNX/RKNN 已含 `exp(cal_a*logit+cal_b)` 标定）；输入必须 stretch，
  不要给 depth 模型加 letterbox 灰边（会显著劣化精度）。
- `prototypes` 在零拷贝路径用 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 绑定为 NHWC
  `[160,160,32]`，与 ONNX NCHW `[32,160,160]` 转置后逐元素一致（FP16 量化误差）。

## 文件

| 文件 | 说明 |
|---|---|
| `bench_rknn.cpp` | 板端 C++ 基准：`info` / `single` / `mem` / `pool`（双模型或单模型多 context，零拷贝输入/输出、core mask、FIFO worker、in-flight window、延迟/吞吐/内存/温度） |
| `rga_letterbox_test.cpp` | RGA NV12→RGB888 letterbox（或 `--stretch`）直写 RKNN 输入 mem fd 验证，对比 CPU 双线性参考与 RKNN 输出；支持 dma-buf 源 fd |
| `rknn_ctypes.py` | 不依赖 lite2 的最小 librknnrt ctypes 封装（UINT8 NHWC 输入、want_float 输出） |
| `export_yolo26_rknn.py` | 官方 YOLO26n-seg/depth FP16 RKNN 导出 + `export_manifest.json` |
| `eval_seg_board.py` | 板端 seg 推理 + CPU 后处理（conf 0.001、class-aware NMS IoU 0.7、max_det 300、mask 阈值 0、letterbox 反变换）→ COCO JSON |
| `eval_depth_board.py` | 板端 depth 推理（stretch 768）+ 逐图 raw/median/logls 指标（Ultralytics DepthMetrics 协议） |
| `eval_coco.py` | 主机 COCOeval（segm/bbox AP50/AP/AP75） |
| `results/benchmark_summary.json` | 全部基准数字汇总（含环境、模型、延迟、内存、RGA、精度、判定、回填默认值） |
| `results/raw/` | 板端原始 JSON 结果（`single_*`、`mem_*`、`pool10_*`、`poolmax_*`、`rga_*`、`depth_eval_*`） |

## 构建与运行

板端（runtime 2.3.2 user-local）：

```bash
g++ -O2 -std=c++17 bench_rknn.cpp -I/home/cat/.local/include \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -pthread -o bench_rknn
g++ -O2 -std=c++17 rga_letterbox_test.cpp -I/usr/include/rga \
  -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib \
  -lrknnrt -lrga -o rga_letterbox_test
```

常用命令：

```bash
# 单 context（core auto/0/1/2）
./bench_rknn single --model models/yolo26n-seg-rk3588.rknn --core auto --runs 80 --json out/seg.json
./bench_rknn single --model models/yolo26n-depth-rk3588.rknn --core auto --runs 50 --json out/depth.json

# 内存（seg×2 + depth×2，dup 共享权重）
./bench_rknn mem --seg-model models/yolo26n-seg-rk3588.rknn --depth-model models/yolo26n-depth-rk3588.rknn \
  --seg-ctx 2 --depth-ctx 2 --seg-cores 0,1 --depth-cores 2,0 --dup 1

# 10 fps 双模型并发（2+2，AUTO；window=4）
./bench_rknn pool --seg-model models/yolo26n-seg-rk3588.rknn --depth-model models/yolo26n-depth-rk3588.rknn \
  --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 15 --window 4

# 最大吞吐（window=16）
./bench_rknn pool ... --fps 0 --seconds 8 --window 16

# RGA 直写（seg letterbox / depth stretch）
./rga_letterbox_test --model models/yolo26n-seg-rk3588.rknn --src-w 1536 --src-h 864 --src-nv12 nyu_1536x864.nv12 --iters 50
./rga_letterbox_test --model models/yolo26n-depth-rk3588.rknn --src-w 1536 --src-h 864 --src-nv12 nyu_1536x864.nv12 --stretch --iters 50
```

精度评测：

```bash
# 板端 depth（官方 NYU Depth V2 Eigen val，654 图）
python3 eval_depth_board.py --model models/yolo26n-depth-rk3588.rknn \
  --images nyu-depth-png/images/val --depths nyu-depth-png/depth/val --out out/depth_eval.json

# 板端 seg（COCO val2017 子集；list 每行: filename image_id width height）
python3 eval_seg_board.py --model models/yolo26n-seg-rk3588.rknn \
  --images val2017 --list image_list.txt --out out/seg_results.json
# 主机 COCOeval
python3 eval_coco.py --gt instances_val2017_subset300.json --pred seg_results.json
```

## 板端基准结果

### 单 context 纯推理（零拷贝 `rknn_run`，warmup 10，seg 80 次 / depth 50 次 / 旧模型 30 次）

| 模型 | core auto p50 / p95 | core0 p50 / p95 | core1 p50 / p95 | core2 p50 / p95 | 标准 API p50 |
|---|---|---|---|---|---|
| YOLO26n-seg 640 | 58.97 / 63.21 ms | 58.45 / 63.80 | 59.46 / 65.57 | 58.86 / 60.54 | 73.45 ms |
| YOLO26n-depth 768 | 132.46 / 132.80 ms | 132.10 / 153.35 | 135.26 / 136.25 | 135.46 / 136.19 | 149.29 ms |
| 旧合并 seg+depth（runtime 2.3.0） | 170.68 / 198.71 ms | 170.17 / 197.65 | 175.09 / 202.93 | 174.75 / 203.98 | 186.13 ms |

### 内存（RSS 增量，dup=1 共享权重）

| 配置 | context | RSS 增量 | HWM 增量 | 备注 |
|---|---|---:|---:|---|
| seg×2 + depth×2 | 4 | 111.6 MB | 107.5 MB | **默认，≤256 MB** |
| seg×2 + depth×2（dup=0） | 4 | 130.2 MB | 126.1 MB | 不共享权重多 ~18.6 MB |
| seg×1 + depth×3 | 4 | 118.7 MB | 114.6 MB | 3+1 不推荐（见下） |
| seg×1 + depth×2 | 3 | 83.4 MB | 79.3 MB | 内存紧张回退 |
| seg×3 + depth×3 | 6 | 175.0 MB | 170.9 MB | 吞吐更高但 10 fps p95 更差 |

### 10 fps 并发（15 s，window=4，除注明外）

| 配置（seg cores / depth cores） | 提交/完成/丢弃 | 端到端 p95 | seg run p95 | depth run p95 | 结论 |
|---|---|---:|---:|---:|---|
| 2+2 **AUTO**（w4） | 120/120/0 | **144.0 ms** | 104.5 ms | 143.3 ms | **默认推荐** |
| 2+2 显式 0,1 / 2,0（w4） | 120/120/0 | 162.3 ms | 105.5 ms | 161.9 ms | 确定性绑核回退 |
| 2+2 显式（w8） | 150/150/0 | 169.7 ms | 105.7 ms | 169.3 ms | 队列加深无收益 |
| 2+2 AUTO（w8 / w16） | 150/150/0 | 170.3 / 172.3 ms | — | — | 队列加深无收益 |
| 1+2（0 / 1,2，w4） | 120/120/0 | 168.8 ms | 67.3 ms | 168.3 ms | 内存紧张回退 |
| 1+2（w8） | 150/150/0 | 175.3 ms | 90.7 ms | 174.8 ms | — |
| 3+1（0 / 0,1,2，w4） | 120/120/0 | 193.1 ms | 154.8 ms | 192.7 ms | **不推荐**（seg 在 core0 与 depth 竞争） |
| 2+1（0,1 / 2，w4） | 90/90/**30** | 536.4 ms | 102.8 ms | 139.6 ms | 容量不足，7.3 fps |
| 3+3（0,1,2 / 0,1,2，w4） | 150/150/0 | 179.7 ms | 124.1 ms | 179.0 ms | 仅需更高吞吐时考虑 |

### 最大吞吐（fps=0，window=16，8 s）

| 配置 | 完成帧数 / 实际 fps | 备注 |
|---|---:|---|
| 2+2 显式（0,1 / 2,0） | 116 / 12.86 fps | 内存 111.6 MB |
| 2+2 AUTO | 120 / 13.19 fps | 10 fps 时 p95 最优 |
| 1+2（0 / 1,2） | 124 / 13.65 fps | 3 context，内存 83.4 MB |
| 3+1（0 / 0,1,2） | 97 / 10.84 fps | 尽管单模型 seg:depth ≈ 1:2.24，仍劣于 2+2/1+2 |
| 3+3（每核 1 seg + 1 depth） | 144 / 16.46 fps | 接近 3/(t_seg+t_depth) 理论上限，内存 175 MB |
| 旧合并 3 context（2.3.0） | 133 / 14.78 fps | 单 context 5.79 fps |
| 单模型 seg×3（cores 0,1,2 / 0,0,0 / AUTO） | 43.92 / 22.95 / 44.42 fps | 验证 core mask 生效 |

### 温升

- 首轮起始 NPU 温度约 39 °C（环境约 33 °C），连续多轮后起始 43–47 °C；12–15 s 满载最高 49 °C，
  全程 NPU devfreq 维持 1 GHz（`rknpu_ondemand`），无降频或异常温升。
- 长时稳定性（10 min）与视频编码并发影响由票 19/21 的整机测试覆盖，本票只记录满载温升趋势。

## 精度评测与判定

### 分割（通过）

- 数据集：COCO val2017 随机子集 300 张（seed 0，含 2148 个标注），`instances_val2017_subset300.json`。
- 评测：相同 COCOeval 代码（maxDets 300，conf 0.001，IoU 0.7，max_det 300，mask 阈值 0）。
- 结果：

| 模型 | mask AP50 | mask AP | bbox AP50 | bbox AP |
|---|---:|---:|---:|---:|
| 官方 PyTorch `yolo26n-seg.pt` | 57.06 | 37.10 | 59.85 | 42.87 |
| RKNN FP16（板端） | 57.01 | 36.54 | 60.04 | 42.68 |
| 差距 | **0.05 点** | 0.56 点 | −0.19 点 | 0.19 点 |

前 100 张同子集：官方 60.91 vs RKNN 61.05（RKNN 高 0.14 点）。**mask mAP50 差距 ≤2 点，通过。**

### 深度（未达到票面阈值）

- 数据集：官方 NYU Depth V2 Eigen test split（Ultralytics `nyu-depth-png` val，654 张，480×640）。
- 预处理：stretch 768×768，RGB；指标按 Ultralytics `DepthMetrics`（逐图平均、GT∈(0.001,100) m、预测裁剪），
  报告 raw / median 对齐 / log-least-squares 对齐。
- 结果：

| 模型 / 协议 | δ1 | AbsRel | RMSE (m) |
|---|---:|---:|---:|
| 官方 ONNX FP32，单尺度，raw | 0.5284 | 0.3043 | 0.8047 |
| 官方 ONNX FP32，单尺度，median 对齐 | 0.7828 | 0.1566 | 0.5714 |
| RKNN FP16，单尺度，raw | 0.5286 | 0.3049 | 0.8040 |
| RKNN FP16，单尺度，median 对齐 | 0.7817 | 0.1570 | 0.5717 |
| RKNN FP16，单尺度，log-LS 对齐 | 0.8285 | 0.1350 | 0.5043 |
| RKNN FP16，hflip TTA + log-LS（150 图子集） | 0.8384 | 0.1317 | — |
| 官方文档：多尺度 + hflip TTA + log-LS | 0.882 | 0.109 | 0.414 |

- RKNN FP16 与官方 ONNX FP32 的单尺度结果一致（δ1 −0.0011，AbsRel +0.0004；含输出 resize 实现差异），
  FP16 量化损失可忽略。
- **判定：未达到票面“深度 AbsRel ≤10%、δ1 ≥0.85”。** 官方 `YOLO26n-depth` 在单尺度部署路径为
  δ1 0.782、AbsRel 15.7%；即使按官方文档的 TTA 协议，AbsRel 10.9% 仍略高于 10%（δ1 0.882 达标）。
  这是模型规模本身的精度上限，不是 RKNN 转换或预处理错误（官方 ONNX 与 RKNN 数值一致；
  单尺度 δ1 0.783 与 Ultralytics 文档给出的单尺度值 0.783 一致）。
- 决策选项（需用户/后续票确认）：
  1. 接受官方基线：单尺度 δ1 0.782 / AbsRel 15.7%，或按官方 TTA 口径 δ1 0.882 / AbsRel 10.9%；
  2. 放宽票面深度阈值到官方单尺度水平；
  3. 换更大规模：`YOLO26m-depth` 官方 TTA δ1 0.921 / AbsRel 8.9% 可达标，但 depth FLOPs 约
     2.78×（130.4B vs 46.9B），FP16 板端单模型预计约 350–400 ms，会突破单帧 p95 ≤250 ms；
     需同时评估 INT8 或降低帧率/分辨率（INT8 深度精度风险官方已警告）。
- 备注：旧合并模型在自定义竖版 NYU test 子集 100 张（letterbox 640）上 median 对齐
  δ1 0.6499 / AbsRel 0.2155、raw δ1 0.4566 / AbsRel 0.2599，明显低于官方 n-depth，且与官方
  NYU val 不可直接比较。

## RGA letterbox 直写 RKNN 输入内存

测试源：1536×864 NV12（真实图像转 NV12），目标 RKNN 输入 mem fd（UINT8 NHWC RGB888，
`w_stride=640/768`）。流程：`imfill(dst, 0x727272)` 填灰边 114 → `improcess(src NV12, dst RGB888,
srect=全图, drect=letterbox 内矩形)` → `rknn_run`。

| 用例 | imfill/improcess | 灰边 | 像素 vs CPU | 模型输出 vs CPU | 耗时 (p50) |
|---|---|---|---|---|---|
| seg letterbox 1536×864→640（inner 640×360，pad 140） | 1 / 1（Run successfully） | border_bad 0/179200 | inner MAD 1.96/255，NCC 0.99655 | detections 线性 MAD 0.079（个别 anchor 差异大） | imfill 0.43 ms + improcess 1.71 ms + run 59.2 ms |
| depth stretch 1536×864→768 | 1 / 1 | 无灰边 | inner MAD 1.08/255，NCC 0.99913 | depth MAD 0.066 m（max 0.154） | imfill 0.59 ms + improcess 1.99 ms + run 132.3 ms |

- 源 dma-buf fd 路径与虚拟地址路径：seg 逐字节一致（0 字节差），depth 43 字节差（0.002%，
  可忽略；如需严格一致可检查源 fd cache sync）。
- RGA 与 CPU 双线性重采样存在相位/插值差异（约 1–2 灰度级，边缘少数像素差更大），
  对 depth 输出有约 0.07 m（stretch）影响；精度评测使用与官方一致的 CPU 预处理。
- **结论：RGA letterbox/stretch 直写 RKNN 输入内存可用，无需回退 dma-heap RGB lease。**

## 旧合并模型复验（升级前对照）

- 模型：`/home/cat/work/robot-webrtc-integration/artifacts/yolo26/yolo26_seg_depth_fp16_rk3588.rknn`
  （29,343,952 B；自定义 YOLO26n-seg + 深度分支 exp16，toolkit 2.3.0，输入 640，三输出
  `detections [1,116,8400]`、`prototypes [1,32,160,160]`、`depth [1,640,640]`，`depth_scale=20.0`）。
- 运行时：**仅 runtime 2.3.0 可加载**；在 2.3.2 上 `rknn_init` 返回 -6（模型/runtime 版本不匹配）。
- 性能：单 context p50 170.7 ms（零拷贝）/ 186.1 ms（标准 API）；3 context 最大吞吐 14.78 fps，
  1 context 5.79 fps（原报告值：单 context ~160 ms、3 context ~12.2 fps，量级一致）。
- 精度：COCO 100 图子集 mask AP50 39.63 / AP 23.52（同子集官方 RKNN 60.59 / 39.56）；
  自定义竖版 NYU test 100 图 median 对齐 δ1 0.6499 / AbsRel 0.2155。
- **结论：不保留为生产基线；升级到 2.3.2 后必须使用官方双模型。**

## 回填给票 19 的默认值

- **模型/工具链**：`YOLO26n-seg` 640 FP16 + `YOLO26n-depth` 768 FP16；RKNN Toolkit2/runtime 2.3.2（<2.5）。
- **Worker/context**：seg×2 + depth×2 = **4 context / 4 worker 线程**，每个模型用
  `rknn_dup_context` 共享权重（RSS 增量 ~112 MB，满足 ≤256 MB）。内存紧张时退
  seg×1 + depth×2（3 context，~83 MB，10 fps p95 169 ms）；不推荐 3+1。
- **core 分配**：默认每 context `RKNN_NPU_CORE_AUTO`（10 fps p95 144 ms，最大 13.2 fps）；
  需要确定性绑核时用 seg cores `{0,1}`、depth cores `{2,0}`（i%3，10 fps p95 162 ms，
  最大 12.9 fps）。3+3（每核 1 seg+1 depth）仅在需要 >13 fps AI 吞吐时考虑（16.5 fps，
  但 10 fps p95 180 ms、内存 175 MB）。
- **队列容量**：AI in-flight/队列窗口 **4**（4–8 范围，默认 4），目标 10 fps（30 fps 输入 stride=3）；
  窗口满丢最新并计数。窗口加深到 8/16 无吞吐收益且 10 fps p95 升到 ~170 ms。
- **输入/输出内存**：RGA 直接写 RKNN 输入 mem fd（seg：灰边 114 + `improcess`；depth：`improcess` stretch），
  UINT8 NHWC、`pass_through=0`；输出用 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 一次性绑定，
  seg detections native stride 120×8400 行（取前 116 行），prototypes `[160,160,32]`，
  depth `[768,768,1]`。
