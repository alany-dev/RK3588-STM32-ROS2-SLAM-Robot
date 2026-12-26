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
  0 丢帧，满足 p95 ≤250 ms；4 context 推理峰值 RSS 增量 **150.9 MB**（init-only 111.6 MB，≤256 MB）。
- 分割精度：COCO val2017 300 图子集 mask mAP50 官方 PyTorch 57.06 vs RKNN FP16 57.07，
  **差距 0.01 个点（≤2，通过）**。
- 深度精度：官方 NYU Depth V2 Eigen val 654 图，单尺度（部署路径）中位对齐
  δ1 **0.781**、AbsRel **15.7%**；2026-12-20 决策接受该实时基线，深度验收阈值调整为
  **δ1 ≥0.78、AbsRel ≤16%**（单尺度中位对齐；原 ≤10%/≥0.85 废止），票 01 关闭。
  官方文档的多尺度 + 水平翻转 TTA + log-least-squares 对齐值为 δ1 0.882、AbsRel 10.9%。详见“精度评测与判定”。
- **`YOLO26m-depth` 纯 PTQ INT8 已满足实时全部口径（2026-12-22）**：654 图 δ1 **0.8377** / AbsRel **13.03%**，
  单 context p95 **158.2 ms**，2+2 10 fps 下 **9.94–9.95 fps、0 丢帧**、e2e p95 **202–223 ms**，纯 NPU 内存 **113.6 MB**，
  相对 FP16 提速 **2.28×**。此前「m-depth INT8 精度与延迟均不达标」的结论来自 `auto_hybrid_cos_thresh=0.999`
  配置，那个配置把权重留在 FP16、根本没量化，**该结论已作废**。详见“更正：m-depth 纯 PTQ INT8…”一节。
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

模型文件位于 `models/`（`*.rknn`、Ultralytics 导出的 `*.metadata.yaml` 与
`export_manifest.json`），导出脚本见 `export_yolo26_rknn.py`（固定 `target_platform=rk3588`、`quantize=16`）。

| 模型 | 文件 / 大小 | 预处理 | 输入 | 输出 |
|---|---|---|---|---|
| YOLO26n-seg | `models/yolo26n-seg-rk3588.rknn`，8,280,994 B | **letterbox** 640，灰边 114，RGB | UINT8 NHWC `[1,640,640,3]`（native attr 为 FP16，绑定前改为 UINT8、`pass_through=0`，normalize 由 runtime/NPU 做） | `detections [1,116,8400]` FP16；`prototypes` native NHWC `[1,160,160,32]` FP16（标准 API 返回 NCHW `[1,32,160,160]`） |
| YOLO26n-depth | `models/yolo26n-depth-rk3588.rknn`，12,621,496 B | **stretch** 到 768×768（`DepthPredictor.scale_fill=True`，不是 letterbox），RGB | UINT8 NHWC `[1,768,768,3]`（同上 UINT8/pass_through=0） | `depth` native NHWC `[1,768,768,1]` FP16（标准 API 为 NCHW `[1,1,768,768]`） |

注意（两个输出查询的布局不同，不要混用）：
- **`RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR`**（本目录零拷贝路径实际绑定的 attr）给出紧凑布局：
  seg `detections [1,116,8400]` FP16 = 1,948,800 B、`prototypes [1,160,160,32]` NHWC =
  1,638,400 B、depth `[1,768,768,1]` = 1,179,648 B；用该 attr 绑定后 guard 区无越界写，
  输出与标准 API `rknn_outputs_get(want_float=1)` / ONNX FP32 对齐（seg output0 线性最大误差约
  0.016、proto 0.007）。
- **`RKNN_QUERY_NATIVE_OUTPUT_ATTR`**（真实 native）则是带填充/NC1HWC2 的布局：
  seg `detections` size_with_stride = 2,016,000 B = 120×8400×2B（116 行有效 + 4 行填充，
  只读前 116×8400 个 FP16 值）；`prototypes` NC1HWC2 `[1,12,160,160,8]` = 4,915,200 B；
  depth size_with_stride = 9,437,184 B（前 589,824 个 FP16 有效）。不要把 NHWC 紧凑尺寸
  当作 native 尺寸，也不要把 120×8400 填充套到 NHWC 绑定上。
- depth 输出是米制（ONNX/RKNN 已含 `exp(cal_a*logit+cal_b)` 标定）；输入必须 stretch，
  不要给 depth 模型加 letterbox 灰边（会显著劣化精度）。
- seg `output0` 的 FP16 原始输出在个别 anchor 上会出现 inf/很大的框值（标准 API 同样出现，
  不是零拷贝布局问题）；后处理会过滤非有限候选（见 `results/raw/rga_seg_outlier_check.json`）。

## NPU/CPU 边界与 INT8 导出（2026-12-23 核对）

- 当前 `models/*.rknn` 是 `quantize=16` FP16 全图导出：`detections [1,116,8400]` 与
  `prototypes [1,160,160,32]` 都由 NPU 产出；CPU 只做 `InputOperator`（seg 10.8 ms）与
  `OutputOperator`（seg 3.3 ms）边界转换，以及 CPU 后处理（NMS/mask 解码）。逐层证据见
  `results/layer_profiles.md`。
- Ultralytics `format="rknn"` 的 **INT8** 导出（v8.4.191+）会在 head 处截断：检测解码
  （DFL/dist2bbox/sigmoid 等）写入 `tail.onnx` 在 CPU 用 ONNX Runtime；segment 的
  prototypes 作为额外图输出仍在 NPU。**这不是 RKNN Model Zoo 的 yolo26 示例**：Model Zoo
  的 `examples/yolo26` 只做检测，`load_onnx(outputs=['/model.23/Sigmoid_output_0',
  '/model.23/Mul_2_output_0'])` 截到 scores/boxes 中间输出，卷积/解码都在 RKNN 内，无
  `tail.onnx`、无 ONNX Runtime。
- 若 seg INT8 需要“检测解码 + prototypes 全在 NPU”，不能直接使用 Ultralytics 的 INT8
  head 截断导出；需用 `rknn_quant_config.py` 对全图 ONNX 自建 INT8，并验证解码输出精度与
  `detections/prototypes` 契约。票 19 的 seg 矩阵要同时记录所用导出路径。
- Roofline 与 10 Hz 预算见 `.scratch/robot-webrtc/research/perception-10hz-budget.md` 与
  `results/roofline/`。

## 文件

| 文件 | 说明 |
|---|---|
| `bench_rknn.cpp` | 板端 C++ 基准：`info` / `single` / `mem` / `pool`（双模型或单模型多 context，零拷贝输入/输出、core mask、FIFO worker、in-flight window、延迟/吞吐/内存/温度） |
| `rga_letterbox_test.cpp` | RGA NV12→RGB888 letterbox（或 `--stretch`）直写 RKNN 输入 mem fd 验证，对比 CPU 双线性参考与 RKNN 输出；支持 dma-buf 源 fd |
| `rknn_ctypes.py` | 不依赖 lite2 的最小 librknnrt ctypes 封装（UINT8 NHWC 输入、want_float 输出） |
| `export_yolo26_rknn.py` | 官方 YOLO26n-seg/depth FP16 RKNN 导出 + `export_manifest.json` |
| `export_mdepth_rknn.py` | YOLO26m-depth FP16（Ultralytics 导出）与 INT8（RKNN-Toolkit2 + 校准集）导出 |
| `eval_seg_board.py` | 板端 seg 推理 + CPU 后处理（conf 0.001、class-aware NMS IoU 0.7、max_det 300、mask 阈值 0、letterbox 反变换）→ COCO JSON |
| `eval_depth_board.py` | 板端 depth 推理（stretch 768）+ 逐图 raw/median/logls 指标（Ultralytics DepthMetrics 协议） |
| `eval_coco.py` | 主机 COCOeval（segm/bbox AP50/AP/AP75） |
| `results/benchmark_summary.json` | 全部基准数字汇总（含环境、模型、延迟、内存、RGA、精度、判定、回填默认值） |
| `results/raw/` | 板端原始 JSON 结果（`single_*`、`mem_*`、`pool10_*`、`poolmax_*`、`pool1_seg3_*`、`rga_*`、`depth_eval_*`、`*mdepth*`）及官方/旧模型基线摘要 JSON |
| `results/mdepth_evaluation.md` | YOLO26m-depth FP16/INT8 追加评估报告（含 2026-12-22 的 INT8 结论更正与三档部署推荐） |
| `results/raw/int8_alt/` | 2026-12-21/22 INT8 替代方案实验的原始 JSON（49 个）：纯 PTQ INT8 / 校准矩阵 / 混合精度五档 / A/B 消融 / flip-TTA / 并发内存 |
| `rknn_quant_config.py` | RKNN 量化构建（纯 PTQ INT8、manual hybrid step1/step2、cfg dump 四条路径） |
| `rknn_graph_io.py` | RKNN/ONNX 图算子与 MACs 导出 |
| `rknn_layer_cost.py` | 把 cfg 张量表映射成算子 / MACs / stage |
| `rknn_layerwise_report.py` | 跑 `accuracy_analysis` 并输出 `error_summary.json` |
| `parse_rknn_profile.py` | 解析 `RKNN_LOG_LEVEL=4` 逐层 profile 日志为 `*_ops.csv` / `*_layers.csv` |
| `make_roofline.py` | 从逐层 profile CSV 生成 NPU Roofline 与 10 Hz 端到端预算图 |
| `results/layer_profiles.md` | seg FP16 / m-depth INT8 逐层 profile 汇总（CPU/NPU 算子落点、Resize 为什么在 CPU、2 ctx/core 收益差异） |
| `results/raw/layer_profiles/` | 原始逐层日志与解析 CSV（2026-12-23） |
| `results/roofline/` | NPU Roofline 图（PNG/SVG）、10 Hz 预算图、逐层 CSV 与 summary.json |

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
| **YOLO26m-depth 768 纯 PTQ INT8**（2026-12-22 追加） | — | **158.1 / 158.2 ms**（100 runs） | — | — | 158.6 ms |
| 旧合并 seg+depth（runtime 2.3.0） | 170.68 / 198.71 ms | 170.17 / 197.65 | 175.09 / 202.93 | 174.75 / 203.98 | 186.13 ms |

### 内存（RSS 增量）

| 配置 | context | init-only RSS 增量（`mem` 模式） | 推理峰值 RSS 增量（`pool` 模式） | 备注 |
|---|---|---:|---:|---|
| seg×2 + depth×2（dup=1） | 4 | 111.6 MB（HWM 107.5 MB） | **150.9 MB**（2+2 AUTO；2+2 显式 150.9 MB，poolmax 153.3 MB） | **默认，≤256 MB** |
| seg×2 + depth×2（dup=0） | 4 | 130.2 MB（HWM 126.1 MB） | — | 不共享权重多 ~18.6 MB |
| seg×1 + depth×3 | 4 | 118.7 MB（HWM 114.6 MB） | 160.8 MB（poolmax） | 3+1 不推荐（见下） |
| seg×1 + depth×2 | 3 | 83.4 MB（HWM 79.3 MB） | 124.9 MB（poolmax；10 fps 运行 122.5 MB） | 内存紧张回退 |
| seg×3 + depth×3 | 6 | 175.0 MB（HWM 170.9 MB） | 217.1 MB（poolmax） | 吞吐更高但 10 fps p95 更差 |

说明：`mem` 模式只创建 context/IO mem，不执行推理；`pool` 模式包含推理时 driver/dma-buf 实际分配，
因此内存验收以推理峰值为准（2+2 峰值 150.9–153.3 MB，仍 ≤256 MB）。

### 10 fps 并发（12–15 s，window=4，除注明外；2+2/2+2 AUTO/1+2/3+1/2+1 为 12 s，w8/w16/3+3 为 15 s）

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
| 2+2 显式（0,1 / 2,0） | 116 / 12.86 fps | 推理峰值内存 153.3 MB |
| 2+2 AUTO | 120 / 13.19 fps | 10 fps 时 p95 最优；推理峰值 153.3 MB |
| 1+2（0 / 1,2） | 124 / 13.65 fps | 3 context，推理峰值 124.9 MB |
| 3+1（0 / 0,1,2） | 97 / 10.84 fps | 尽管单模型 seg:depth ≈ 1:2.24，仍劣于 2+2/1+2 |
| 3+3（每核 1 seg + 1 depth） | 144 / 16.46 fps | 接近 3/(t_seg+t_depth) 理论上限，推理峰值 217.1 MB |
| 旧合并 3 context（2.3.0） | 133 / 14.78 fps | 单 context 5.79 fps |
| 单模型 seg×3（cores 0,1,2 / 0,0,0 / AUTO） | 43.92 / 22.95 / 44.42 fps | 验证 core mask 生效 |

### 温升

- 首轮起始 NPU 温度约 39 °C（环境约 33 °C），连续多轮后起始 43–47 °C；运行期间每 0.5 s 采样温度，
  12–15 s 满载最高 49 °C。devfreq 只在运行结束后读取一次，为 1 GHz（`rknpu_ondemand`）；
  未记录全程频率曲线，长时降频/稳定性由票 19/21 整机测试覆盖。

## 精度评测与判定

### 分割（通过）

- 数据集：COCO val2017 随机子集 300 张（seed 0，含 2148 个标注），`instances_val2017_subset300.json`。
- 评测：同一 COCOeval 代码（默认 maxDets [1,10,100] 统计口径；预测侧 conf 0.001、IoU 0.7、
  max_det 300、mask logits 阈值 0）。官方 PyTorch 与 RKNN 使用同一 GT JSON 与 COCOeval 脚本。
- 结果：

| 模型 | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP |
|---|---:|---:|---:|---:|---:|
| 官方 PyTorch `yolo26n-seg.pt` | 57.06 | 37.10 | 40.37 | 59.85 | 42.87 |
| RKNN FP16（板端） | 57.07 | 36.77 | 40.21 | 60.06 | 42.95 |
| 差距（官方−RKNN） | **−0.01 点** | 0.33 点 | 0.16 点 | −0.21 点 | −0.08 点 |

前 100 张同子集：官方 60.91 vs RKNN 60.80（差 0.11 点）。**mask mAP50 差距 ≤2 点，通过。**
（RKNN 后处理按 Ultralytics 连续框裁剪 mask、bbox 直接取检测框；bbox AP 与 mask AP50 同口径可比。）

### 深度（未达到票面阈值）

- 数据集：官方 NYU Depth V2 Eigen test split（Ultralytics `nyu-depth-png` val，654 张，480×640）。
- 预处理：stretch 768×768，RGB；指标按 Ultralytics `DepthMetrics`（逐图平均、GT∈(0.001,100) m、预测裁剪），
  报告 raw / median 对齐 / log-least-squares 对齐。
- 结果（RKNN 输出 resize 使用 bilinear align_corners=True，与 Ultralytics 一致；median 对齐排除非有限值）：

| 模型 / 协议 | δ1 | AbsRel | RMSE (m) |
|---|---:|---:|---:|
| 官方 ONNX FP32，单尺度，raw | 0.5284 | 0.3043 | 0.8047 |
| 官方 ONNX FP32，单尺度，median 对齐 | 0.7828 | 0.1566 | 0.5714 |
| RKNN FP16，单尺度，raw | 0.5286 | 0.3048 | 0.8046 |
| RKNN FP16，单尺度，median 对齐 | 0.7813 | 0.1572 | 0.5727 |
| RKNN FP16，单尺度，log-LS 对齐 | 0.8277 | 0.1354 | 0.5058 |
| RKNN FP16，hflip TTA + log-LS（150 图子集） | 0.8384 | 0.1317 | — |
| 官方文档：多尺度 + hflip TTA + log-LS | 0.882 | 0.109 | 0.414 |

- RKNN FP16 与官方 ONNX FP32 的单尺度结果一致（δ1 −0.0015，AbsRel +0.0006，RMSE +0.0013），
  FP16 量化损失可忽略。
- **判定（2026-12-20 决策）**：按原票面“深度 AbsRel ≤10%、δ1 ≥0.85”未达到；用户接受
  `YOLO26n-depth` FP16 单尺度实时基线，将深度验收阈值调整为 **δ1 ≥0.78、AbsRel ≤16%**
  （单尺度中位对齐），其余验收项（seg mAP50 差距 ≤2 点、seg+depth p95 ≤250 ms、10 fps、内存 ≤256 MB）不变。
  这是模型规模本身的精度上限，不是 RKNN 转换或预处理错误（官方 ONNX 与 RKNN 数值一致；
  单尺度 δ1 0.783 与 Ultralytics 文档给出的单尺度值 0.783 一致）。
- `YOLO26m-depth` 追加评估显示：FP16 单尺度 median δ1 0.839 / AbsRel 12.8% 满足新精度阈值，
  但单 context p95 392.8 ms、2+2 10 fps 仅 4.99 fps、推理峰值 RSS 366.5 MB；INT8 精度与延迟均不达标。
  因此实时 10 fps 路径保留 `YOLO26n-depth` FP16，m-depth 仅作非实时高精度候选（见下节）。
- 备注：旧合并模型在自定义竖版 NYU test 子集 100 张（letterbox 640）上 median 对齐
  δ1 0.6499 / AbsRel 0.2155、raw δ1 0.4566 / AbsRel 0.2599，明显低于官方 n-depth，且与官方
  NYU val 不可直接比较。

## RGA letterbox 直写 RKNN 输入内存

测试源：1536×864 NV12（真实图像转 NV12），目标 RKNN 输入 mem fd（UINT8 NHWC RGB888，
`w_stride=640/768`）。流程：`imfill(dst, 0x727272)` 填灰边 114 → `improcess(src NV12, dst RGB888,
srect=全图, drect=letterbox 内矩形)` → `rknn_run`。

| 用例 | imfill/improcess | 灰边 | 像素 vs CPU | 模型输出 vs CPU | 耗时 (p50) |
|---|---|---|---|---|---|
| seg letterbox 1536×864→640（inner 640×360，pad 140） | 1 / 1（Run successfully） | border_bad 0/179200 | inner MAD 1.96/255，NCC 0.99655 | detections 线性 MAD 0.079（个别 anchor 原始 FP16 值溢出/inf，标准 API 同样存在） | imfill 0.43 ms + improcess 1.71 ms + run 59.2 ms |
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

## YOLO26m-depth 追加评估（FP16 / INT8）

目的：判断 `YOLO26m-depth` 768 FP16/INT8 能否同时满足当时票面的 **AbsRel ≤10%、δ1 ≥0.85、单帧 p95 ≤250 ms**。
完整报告见 [results/mdepth_evaluation.md](results/mdepth_evaluation.md)，原始 JSON 见 `results/raw/*mdepth*`。

| 指标 | 原阈值 | m-depth FP16 | m-depth INT8 |
|---|---:|---:|---:|
| δ1（NYU val 654，median 对齐） | ≥0.85 | 0.8386 | 0.6911 |
| AbsRel（median 对齐） | ≤10% | 12.81% | 20.93% |
| δ1 / AbsRel（log-LS 对齐） | — | 0.8669 / 11.96% | 0.8038 / 14.49% |
| 单 context 零拷贝 p50 / p95 | p95 ≤250 ms | 358.4 / 392.8 ms | 359.7 / 360.7 ms |
| 2+2 AUTO 10 fps（10 s）：实际 fps / 丢帧 / e2e p95 | 10 fps、p95 ≤250 ms | 4.99 / 47%/773.9 ms | 5.10 / 46%/766.4 ms |
| 2+2 推理峰值 RSS 增量 | ≤256 MB | 366.5 MB | 732.3 MB（观察值） |

- 官方 ONNX FP32 单尺度基线：median δ1 0.8394 / AbsRel 12.79%（RKNN FP16 与之差 <0.1%）。
- INT8 使用 `auto_hybrid_cos_thresh=0.999` + 32 张 NYU train 校准图；weight 内存 44.07 MB（FP16 44.21 MB），
  几乎未压缩权重，速度无改善且精度明显下降（median δ1 −0.147、AbsRel +8.1 个百分点）。
- **结论：按原阈值三项，m-depth FP16/INT8 均不能同时满足。** 2026-12-20 决策将深度验收阈值调整为
  δ1 ≥0.78 / AbsRel ≤16% 后，FP16 精度达标（0.8386 / 12.81%），但单 context p95 392.8 ms、
  2+2 10 fps 仅 4.99 fps、推理峰值 RSS 366.5 MB，仍不满足实时延迟/吞吐/内存要求；INT8 精度与延迟均不达标。
  官方 TTA（0.921/8.9%）需多次推理，延迟更不可能满足 p95≤250 ms。实时 10 fps 感知保留
  `YOLO26n-depth` FP16；m-depth 仅适合非实时高精度路径或升级硬件后评估。
- **⚠ 上面「INT8 精度与延迟均不达标」已于 2026-12-22 被推翻，见下一节。** 那个结论来自
  `auto_hybrid_cos_thresh=0.999` 配置，它把权重留在 FP16，根本没量化。

## 更正：m-depth 纯 PTQ INT8 满足实时全部口径（2026-12-22）

> 本节是后续实验的结论，**不改写上面的原始记录**；上面的表与数字保持 2026-12-20 当时的样子。
> 原始测量数据见 `tools/npu/yolo26/results/raw/int8_alt/`（旧 effort 文档已清理，保留原始数据）。

### 上节错在哪

1. **"auto_hybrid 下权重基本保持 FP16" 被当成了 "INT8 不行"**。`auto_hybrid_cos_thresh=0.999`
   把权重留在 FP16（44.07 MB vs 全 FP16 44.21 MB），所以既不提速也不保精度。换成**纯 PTQ INT8**
   （`quantized_dtype='w8a8'`、`quantized_algorithm='normal'`、`quantized_method='channel'`、
   32 张 NYU train 校准、`auto_hybrid=False`）一次同时解决延迟和精度。
2. **"NPU 算力仍受 FLOPs 限制，FP16 358 ms 已超预算" 混淆了 FP16 与 INT8 的算力**：358 ms 是
   FP16 路径，INT8 是 158 ms。
3. 上节记录的「INT8 2+2 推理峰值 RSS 732.3 MB（疑似并发分配/泄漏）」已查明是
   **`rknn_dup_context`（dup=1）造成的，不是模型也不是泄漏**：同 12 s/120 帧 dup=0 只增 177.4 MB，
   `bench_rknn mem` 纯 NPU 口径 dup=1 为 113.6 MB、dup=0 为 143.4 MB。

### 实测

| 指标 | 阈值 | 纯 PTQ INT8 | FP16（对照） |
|---|---:|---:|---:|
| δ1 / AbsRel（654 图，median 对齐） | ≥0.78 / ≤16% | **0.8377 / 13.03%** | 0.8386 / 12.81% |
| δ1 / AbsRel（654 图，log-LS 对齐） | — | 0.8615 / 12.24% | 0.8669 / 11.96% |
| 单 context p50 / p95（core 0，100 runs） | p95 ≤250 ms | **158.1 / 158.2 ms** | 360.3 / 360.5 ms |
| 2+2 10 fps：实际 fps / 丢帧 / e2e p95 | 10 fps、p95 ≤250 ms | **9.94–9.95 / 0 / 202.3–223.4 ms** | 4.94 / 59% / 810.0 ms |
| 纯 NPU 内存（`mem` 模式，dup=1） | ≤256 MB | **113.6 MB** | — |
| 权重 / 内部内存 | — | 22.24 / 23.59 MB | 44.21 / 122.68 MB |

**四项全部达标。** 相对 FP16 提速 2.28×，精度代价仅 δ1 −0.09 点 / AbsRel +0.22 点。

### 部署推荐（三档）

| 档位 | 配置 | δ1 / AbsRel | 延迟 / 吞吐 | 适用 |
|---|---|---|---|---|
| **实时档（推荐）** | m-depth 768 纯 PTQ INT8，2+2，seg `0,0` / depth `1,2`，dup=0 | 0.8377 / 13.03% | p50 158.1 ms；10 fps e2e p95 202.3–223.4 ms、0 丢帧 | 可替掉实时路径的 n-depth FP16（δ1 0.781 / AbsRel 15.7% / p95 132–153 ms）：精度高 5.7 点，单帧多约 26 ms |
| 准实时档 | 同上，1+1 | 同上 | 5.69 fps、丢 49%（**不满足 10 fps**） | 仅 <6 fps 场景 |
| 离线高精度档 | 纯 INT8 + flip-TTA | 0.8417 / 12.83% | 2× 单帧 | 建图、回环校正 |

### 已排除的路线

- **加大校准集 / 换校准算法**：不敏感。normal×128 只 +0.04 点 δ1，构建 311→1137.7 s；
  kl×32 为 +0.21 点 / −0.26 点，同样更贵。**32 图 + normal 就够。**
- **手工混合精度（FP16 白名单）**：双否。五档延迟 +7.9%～+22.5%；覆盖 Resize/注意力/Clip/Exp 的三档
  δ1 崩到 0.6765–0.6775。A/B 消融 + 比特级比对锁定**唯一致害张量是
  `/model.10/m/m.0/attn/MatMul_1_output_0_mm` 与 `/model.22/m.0/m.0.1/attn/MatMul_1_output_0_mm`**
  （SDPA 的 Q·Kᵀ），其余 softmax/PV 乘/Resize 的 FP16 回退是逐位零影响的空操作。
  **想回退就只回退 head 段，绝不要动 SDPA 的 Q·Kᵀ。**
- **QAT / 微调**：不做。单图训练步 8.1–31.4 s（一轮 107–416 min）、`format=rknn` 被 exporter 拒绝、
  modelopt 与 onnx 版本冲突。

### 剩余空间

单帧 158.1 ms 对单核 INT8 稠密算力下界（约 133 ms）只剩 19% 余量，**不会有第二个 2×**。
再要快只能靠 3+3 并发或多核分配，不是量化能解决的。

## 更正：20 Hz 吞吐与 core mask（2026-12-22 下午；20 Hz 为历史实验，当前验收为 10 Hz 同帧）

用户问「能否进一步实现 20 Hz 推理频率」。结论：**m-depth INT8 只有独占 NPU 时能到 20 Hz**。

### 吞吐曲线（m-depth INT8，AUTO，`--fps 0`，dup=0）

| context | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| fps | 6.36 | 12.42 | 17.33 | **19.05** | 19.60 | 19.69 |
| run p95 ms | 158 | 164 | 171 | 241 | 311 | 369 |
| RSS MB | 59 | 111 | 163 | 215 | 267 | 319 |

3 个 NPU 核在 4 context 就饱和（串行上界 3×6.36 = 19.1 fps），x5/x6 只多花内存和延迟。
**4 context AUTO 是唯一甜点**：19.05 fps（上界的 99.7%）+ 215 MB 仍在 256 MB 内。

### 20 Hz 服务（4 context AUTO，dup=0，30 s）

19.12 fps、584 帧、**掉 16（2.7%）**、e2e p95 **618 ms**、RSS **213 MB**、NPU 47.2 °C（峰 48.1）、
频率全程 1 GHz 无降频。**这个 p95 是排队延迟**（4 个 context 排队，run p95 仍只有 241 ms），
所以 20 Hz 与「p95 ≤ 250 ms」互斥——要 250 ms 就得回到 ≤2 context，即 ≤12.4 fps。

### 与 seg 共存：到不了 20 Hz

seg×1 + depth×4 @20 Hz = **12.66 fps、掉 65 帧**；seg×2 + depth×4 = 14.44 fps、掉 50 帧（RSS 281 MB 越界）。
任何 seg + m-depth 组合的天花板是 12.6–14.5 fps。反推需求：m-depth 3160 ms/s + seg 900 ms/s
= 4060 ms/s，而 3 核只有 3000 ms/s，**缺 35%**。

### core mask 的真实行为（更正）

`--seg-cores` 只接受 0/1/2（`scripts/bench_rknn.cpp:105`），超出直接 `bad core` 退出；mask 用 `|=`
合成，**重复核号等于没写**——`0,0,0` 实际是 mask=1（单核）。depth 单模型三 context 实测：

| 绑核 | AUTO | `0,1,2` | `0,1` | `0,0,0` |
|---|---|---|---|---|
| fps | **17.64** | 17.10 | 12.75 | **7.15** |

`AUTO` 只比显式三核快 3%，两者基本等价；**真正要避开的是重复核号**（单核自杀，掉 59%）。
上面「单模型 seg×3（cores 0,1,2 / 0,0,0 / AUTO）」那行的 22.95 fps 就是同一现象的早期数据。
两个模型各自分核（2+2 的 seg `0,0` / depth `1,2`）仍然有效，因为每个模型的 mask 覆盖了不同的核。

### n-depth 作 20 Hz 对照

`YOLO26n-depth` x3 AUTO：maxthru 20.30–20.55 fps；@20 Hz **19.82 fps / 零丢帧 / e2e p95 176 ms /
140 MB**。精度 δ1 0.7813 / AbsRel 15.72%，比 m-depth 低 5.7 点，距本表 0.78 的验收线只差 0.0013。

### 一个被实测否掉的思路

「n-depth 20 Hz 主干 + m-depth 低帧率精修」的双时间线**不成立**：`bench_rknn` 的双模型模式
一帧要串行跑完 seg 和 depth（单帧 305 ms），n-depth x2 + m-depth x2 @20 Hz 只有 10.51 fps、掉 133 帧。
要它成立必须改成两个独立队列按时间戳配准，那是应用层的实现，本 bench 测不了。

逐层剖析（171 层，单帧 158.6 ms）：ConvExSwish 88 层 71.5%、Resize 5 层 11.8%（0 MAC 纯搬运）、
exSDPAttention 6.0%、Concat 4.7%，**NPU 有效利用率 99.9%**，无 MAC 的搬运/注意力算子合计 ≈31.5 ms（19.8%）。
原始 JSON 在 `results/raw/int8_alt/hz20/`（旧报告已清理，保留原始数据）。

## 回填给票 19 的默认值（2026-12-20，历史；2026-12-23 重对齐见票 19）

> **2026-12-23 10 Hz 重对齐**：当前验收以 `robot-webrtc-spec` 票 19 为准：seg/dep 同帧、融合 10 Hz、采集 SOF→发布 p95 ≤100 ms；seg 默认 640 letterbox / dep 默认 768 stretch，各自独立 DMA-BUF/RGA；EIS lookahead 默认关闭；seg 部署目标 INT8；seg/dep `n/s/m × FP16/INT8`，dep 另测 `linear/nearest`；同票并行剪枝+蒸馏；ctx/core 以最小可行布局收口；10 Hz 预算见 `.scratch/robot-webrtc/research/perception-10hz-budget.md`。

- **模型/工具链**：`YOLO26n-seg` 640 FP16 + `YOLO26n-depth` 768 FP16；RKNN Toolkit2/runtime 2.3.2（<2.5）。
- **Worker/context**：seg×2 + depth×2 = **4 context / 4 worker 线程**，每个模型用
  `rknn_dup_context` 共享权重（推理峰值 RSS 增量 ~151 MB，init-only ~112 MB，满足 ≤256 MB）。
  内存紧张时退 seg×1 + depth×2（3 context，推理峰值 ~125 MB，10 fps p95 169 ms）；不推荐 3+1
  （本票实测的 3+1 = seg×1 + depth×3，p95 193 ms、最大 10.8 fps）。
- **core 分配**：默认每 context `RKNN_NPU_CORE_AUTO`（10 fps p95 144 ms，最大 13.2 fps）；
  需要确定性绑核时用 seg cores `{0,1}`、depth cores `{2,0}`（i%3，10 fps p95 162 ms，
  最大 12.9 fps）。3+3（每核 1 seg+1 depth）仅在需要 >13 fps AI 吞吐时考虑（16.5 fps，
  但 10 fps p95 180 ms、推理峰值内存 217 MB）。
- **队列容量**：AI in-flight/队列窗口 **4**（4–8 范围，默认 4），目标 10 fps（30 fps 输入 stride=3）；
  窗口满丢最新并计数。窗口加深到 8/16 无吞吐收益且 10 fps p95 升到 ~170 ms。
- **可选升级（2026-12-22）**：要用更大精度余量时，depth 侧可换 `YOLO26m-depth` 768 **纯 PTQ INT8**
  （654 图 δ1 0.8377 / AbsRel 13.03%，单 context p50 158.1 ms，2+2 10 fps 0 丢帧、e2e p95 202–223 ms，
  纯 NPU 内存 113.6 MB）。相比 n-depth FP16 精度高 5.7 点 δ1，代价是单帧多约 26 ms、e2e p95 多约 58 ms，
  仍在 250 ms 内。**模型直接从 FP16 转成纯 PTQ INT8 时不要传 `auto_hybrid_cos_thresh`**，那是上一个
  「INT8 不提速也不保精度」结论的成因。
- **输入/输出内存**：RGA 直接写 RKNN 输入 mem fd（seg：灰边 114 + `improcess`；depth：`improcess` stretch），
  UINT8 NHWC、`pass_through=0`；输出用 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 一次性绑定紧凑布局
  （seg detections `[1,116,8400]` 1,948,800 B、prototypes `[160,160,32]` 1,638,400 B、depth
  `[768,768,1]` 1,179,648 B）；不要与 `RKNN_QUERY_NATIVE_OUTPUT_ATTR` 的 120×8400=2,016,000 B
  填充/NC1HWC2 布局混用。

## WP0 测量底座与 C++ seg 后处理参考（票 19，2026-12-24）

> 详细结果、数字、口径与局限见 `results/ablation/wp0_bench.md`；原始 JSON/执行脚本在
> `results/raw/ablation/wp0/`（dup-context 证据在 `diag/`）。

- `bench_rknn.cpp` 扩展（保留旧 CLI）：`--post none|seg|depth|both`（single/pool）；
  `--src-w/--src-h`；`--depth-post-w/--depth-post-h`；`--seg-input-file/--depth-input-file`；
  `--monitor-hz`（pool 1Hz RSS/HWM/温度/频率采样进 JSON）。
- core token：`auto`、`all`、`0/1/2`（单核 1/2/4）、`3..7`（组合掩码）、`0_1_2`/`CORE_0_1_2`→7；
  `--seg-cores 7,7 --depth-cores 7,7` 可用；旧的逗号分隔按 context 语义保持。
  **注意：所有 context 都用 7 在多 context pool 下会严重退化（2+2 core7 p95 549ms、丢 25/100 帧）；
  多 context 用 AUTO 或按模型分核。**
- 新增 `batch` 模式：`--model M --batch 1|2|3 [--cores ...] [--seconds 5]`；
  实现为 N 个 context、每波 N 帧（RKNN 2.3.2 无 batch 维 API），不是真实 batch tensor。
- JSON schema `bench_rknn/2`（`schema_version:2`）：模型 SHA256/字节、`post`、`pair_max_ms`、
  `seg_frame_ms`/`depth_frame_ms`、`seg_run_ms`/`depth_run_ms`、`seg_post_ms`/`depth_post_ms`、
  `depth_post_convert_ms`/`depth_post_resize_ms`、`post_meta`、`depth_output` qnt、`monitor.samples[]`。
- **dup 注意**：`--dup 1 --post` 会 stderr 警告并写 `dup_post_warning:true`。实测 RKNN 2.3.2 下
  `rknn_dup_context` 的 dup context 的 native NHWC seg 输出不会被写入（2 个 seg ctx 只一半帧有检测；
  标准 API 下 base/dup 输出一致）。带 post/读 native 输出的 pool 请用 `--dup 0`；
  dup=1 的纯 `rknn_run` 计时仍可参考。
- `seg_decode.hpp` / `seg_decode.cpp`：C++17 无第三方依赖的 YOLO26n-seg 640 one2many 参考解码。
  输入 detections `[116,8400]`（4 xywh + 80 class + 32 coeff，channel-major，FP16/FP32）与
  prototypes（native NHWC `[1,H,W,32]` 或标准 API NCHW `[32,H,W]`，FP16/FP32）；conf 0.001、
  class-aware NMS IoU 0.7、max_det 300、mask 阈值 0.0、letterbox 逆变换、bbox-local 两段 bilinear；
  输出原图坐标框/类别/分数与框内 mask（0/1）。
- `seg_decode_test.cpp`：板端 `run`（模型 zero-copy native 输出 → dump f16 fixture + C++ 解码 JSON）、
  `decode`（离线 fixture）、`bench`（纯解码计时）；`seg_decode_check.py` 对比 `eval_seg_board.py`
  （synthetic 297 框 0 差异；24 张真实图 4704/4746 框全等、mask 0 像素差，未匹配 42/45 框来自 NMS 分数
  并列时 numpy quicksort 非稳定排序，见报告 §3）。

板端构建（runtime 2.3.2 user-local）：

~~~bash
g++ -O3 -std=c++17 -pthread bench_rknn.cpp seg_decode.cpp -I. \
  -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt \
  -o bench_rknn
g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN seg_decode_test.cpp seg_decode.cpp -I. \
  -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt \
  -o seg_decode_test
~~~

常用命令（板端；NPU 共享时用 flock /tmp/t19_npu.lock）：

~~~bash
# seg 正确性（合成；真实 24 图；真实模式会起模型并 dump fixture）
python3 seg_decode_check.py synthetic --cpp ./seg_decode_test --work check/synth
python3 seg_decode_check.py real --cpp ./seg_decode_test \
  --model models/yolo26n-seg-rk3588.rknn --images val2017 \
  --list subset/image_list.txt --limit 24 --work check/real

# pool+post：n-seg FP16 + n-depth INT8 640×480，2+2 AUTO，post both，dup=0
./bench_rknn pool --seg-model models/yolo26n-seg-rk3588.rknn \
  --depth-model t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
  --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto \
  --fps 10 --seconds 10 --window 4 --dup 0 --post both \
  --seg-input-file seg_in_640.rgb --depth-input-file inputs/depth_in_640x480.rgb \
  --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 \
  --json out.json

# single + post / CORE_0_1_2 / batch 示例
./bench_rknn single --model models/yolo26n-seg-rk3588.rknn --core 0 --runs 30 --post seg \
  --input-file seg_in_640.rgb --src-w 1536 --src-h 864 --json out_single.json
./bench_rknn single --model models/yolo26n-seg-rk3588.rknn --core 7 --runs 80 --json out_core7.json
./bench_rknn batch --model models/yolo26n-seg-rk3588.rknn --batch 3 \
  --cores auto,auto,auto --seconds 5 --json out_batch3.json
~~~

当前候选组合（lead 2026-12-24）n-seg FP16 + n-depth INT8 640×480 的 2+2 AUTO post both：
model_max p95 105.4 ms、e2e p95 105.5 ms、seg post p50/p95 44.1/44.5 ms、RSS 增量 134.2 MiB；
1+1 分核 / 1+2 因单 seg context 的 run+post ≈102 ms > 100 ms 在 10 Hz 下排队（p95 389 / 292 ms），
seg 参考后处理是当前临界路径。详见 `results/ablation/wp0_bench.md`。

## 生产路径门、cache-sync 修复与 seg 后处理优化（票 19，2026-12-25）

- **seg 后处理优化**（`seg_decode` 新增 `SegPostOptions`：`mask_mode`、`threads`、`simd`、`fast_bilinear`、`reuse_output`、`worker_affinity`）：
  NYU 参考 47.52/47.60 ms → **Model mask 2.88/2.99 ms**（4 线程 A76 + SIMD + 可分离双线性；像素加权 IoU 0.99906，mask 像素 17.6%）；
  Image bit-exact **7.52/7.57 ms**（与参考 0 像素差）；Proto 1.88 ms 但 IoU 0.912 不推荐。默认选项行为与参考一致。
  接入 pool（`--dup 0 --post both`，整进程 taskset A76）2+2 AUTO e2e p50/p95 **62.33/64.00 ms**，
  1+1 分核 **64.39/64.88 ms**（未绑核轮次曾见 59.65/64.02 与尾部 105.26 ms）；详见 `results/ablation/seg_postprocess_opt.md`。
- **生产路径门**（`results/ablation/prod_path_gate.md`）：depth 654/654 帧生产 `RknnModelExecutor`（RGA stretch→零拷贝→native INT8）**PASS**
  （median δ1 **0.79839**、AbsRel **14.841%**，与同 NV12 cv2 参考差 −0.005/+0.145pp）；seg 单帧 5/5 fixtures 与标准 API 逐 bit 一致，
  30 图高置信 ≥0.25 匹配 158/169（93.5%，mask IoU 0.962）。
- **cache-sync 缺陷与修复**（`1be2529`）：RGA 写 input mem 后缺 `rknn_mem_sync` 导致第 2 帧起间歇读到旧 cache
  （core0 8/15、core7 6/10 clean）；修复为 RGA 后 `BIDIRECTIONAL`、读 output 前 `FROM_DEVICE`，修复后 core0/core7 各 15/15 逐 bit 干净。
- **seg 生产 COCO AP（300 图）**：16:9 拉伸协议生产 RGA mask AP50 **50.46** vs cv2 **50.84**；
  16:9 中心裁剪模拟生产 RGA **54.04** vs cv2 **55.58**（均低于 56.07 门槛）；4:3 letterbox 协议 57.07 不能外推到 16:9 部署帧。
  16:9→4:3 中心裁剪缓解方案（内区 640×480，丢左右各 12.5% 视场）：生产 RGA **55.50** / cv2 **56.80**（裁剪 GT 1781 标注），
  同 GT bbox AP50 比 16:9 直接 letterbox 高 **+3.0**（生产 56.17→59.28）。真实机器人 16:9 帧精度待验证。
- **CPU 亲和性（2026-12-25）**：RKNN `rknn_run()` 内的 CPU 算子（depth 3 个 CPU Resize、seg CPU 阶段）与输出拷贝都在 worker 线程执行。
  整进程 taskset 对照：A76（4-7）2+2 stage p95 **65.2 ms**（seg run 60.6 / depth 40.1），A55（0-3）**108.1 ms**（seg 100.1 / depth 69.8）。
  worker 未绑定时内核随机落核，同一配置 depth run p50 在 39/69 ms 间跳。AV 节点默认改为 `worker_cpus={4,5,6,7}`（A76）、
  `control_cpus={0,1,2,3}`（A55）；smoke 新增 `--worker-cpus/--control-cpus`。绑核后 10 分钟长跑（600 s、6000/6000 帧、0 丢帧/超时/过期、板上无其它 NPU 进程）：
  2+2 p50/p95/p99/max **63.1/64.7/69.5/71.8 ms**，1+1 **63.4/64.3/64.7/67.2 ms**（stage 级，无采集/EIS/视频并发；
  若板上另有空闲 AV 节点占用 4 个 context，2+2 p95 为 68.6 ms）。
  详见 `results/ablation/perception_stage_smoke.md` §6。
- **20 Hz 模型侧（2026-12-25，bench pool post both，A76 taskset）**：2+2 在 20 fps 定频 10 s 下 200/200 帧、0 丢弃、e2e p50/p95 **63.6/65.7 ms**；
  `fps 0` 无上限时 2+2 27.7 fps、3+3 31.9 fps（3+3 RSS 236 MB，接近 256 MB 门槛）。→ 模型侧 2+2 可支撑 20 Hz 节拍，
  但每帧延迟仍 ~64 ms；20 Hz 低延迟（每帧 ≤50 ms）需模型再快 2.5–3×。详见 `results/ablation_report.md` §11.2.1。
- **AV 节点**：板端 colcon 构建 `robot_webrtc_av` 通过；`capture_enabled=false perception_enabled=true` 启动成功，
  `PerceptionStage::start()` 加载 4 个 RKNN context（RSS ~143 MB），日志 `rknn=found rga=found`；无相机（`/dev/video11` 缺失）未跑真实帧流。
- 新增脚本：`prod_gate_*.{py,cpp}`（生产路径门）、`prod_gate_seg_ap_eval.py`、`seg300_crop_16x9.py`、`seg300_crop43_16x9.py`、`seg300_remap_to_crop43.py`（seg AP/16:9 与 4:3 中心裁剪模拟）；
  原始结果在 `results/raw/ablation/prod_gate/` 与 `results/raw/ablation/wp0/post_opt/pool_post_opt/`。

## 融合后处理与 av-perception 系统冒烟（票 20，2026-12-26）

- `perception_system_smoke.cpp` 串起 `PerceptionStage`（真实 RKNN/RGA）+ `PerceptionProcessor`（seg decode / ByteTrack /
  depth / metric3d 后处理 / 2D-3D 融合 / 位姿补偿 / `av-perception` 编码）+ MPP `EncodeStage` 并发。
- 1080p30 合成源、10 Hz、2+2、A76 绑核（workers `4,5,6,7`、control `5`）、10 分钟：6000/6000 帧发布，
  0 丢帧/超时/过期/降级，**SOF→`av-perception` publish p95 93.585 / p99 94.085 / max 100.764 ms**（EIS bypass 几何，
  SOF 回填 16.4 ms V4L2 SOF→DQ；≤100 ms 硬门槛通过）；并发 MPP 1080p30 编码 18000/18000 帧、0 丢帧，
  encode p95 6.632 ms（仅编码基线 6.767 ms）；消息 max 45.6 KB；分阶段 p95：seg 1.877 / depth 6.067 / plane 0.474 /
  target 0.287 / speed 0.021 / comp 0.015 / codec 0.324 ms。
- EIS 元数据/`k_stab` 1536×864（lookahead=0）60 s：publish p95 90.974 ms；真实 EIS warp 待票 24 复测。
- 离线生产代码对票 05 fixture：45 帧 0 mismatch（`tools/perception/results/ticket20_production_check.json`）。
- 结果、亲和性对照与边界见 `results/ablation/perception_system_smoke.md`；原始 JSON 在
  `results/raw/ablation/perception_system/`。
