# 生产路径契约/正确性门（ticket 19 · prod_path_gate）

日期：2026-12-24  
工作树：`.agents/worktrees/ticket-19-av-perception`（分支 `ticket-19-av-perception`，HEAD `1be2529`；缺陷修复见 §3.5）  
板端：RK3588（`cat@192.168.188.6`）；RKNN runtime 2.3.2（`/home/cat/.local`，`-lrknnrt`）；RGA API `1.10.1_[9]`；板端 Python 3.12.3 / OpenCV 4.6.0 / NumPy 1.26.4。  
板端工作目录：`/home/cat/work/npu-bench/t19-av/prod_gate/`。

## 0. 结论摘要

1. **Depth（主要门）：PASS**。654/654 张 NYU val 16:9 模拟帧跑通生产 `RknnModelExecutor`（RGA stretch → RKNN 零拷贝输入 → native INT8 输出 → Python 反量化/逆 resize）。**median 对齐 δ1=0.79839（≥0.78）、AbsRel=14.841%（≤16%）、RMSE=0.55707**；与同 NV12 的 cv2+标准 API 参考（δ1=0.80343、AbsRel=14.697%、RMSE=0.55122）仅差 **-0.00504 / +0.145pp / +0.00585**。与原始 cv2 参考（0.80351 / 14.707% / 0.55222）差 **-0.00512 / +0.134pp / +0.00485**。raw/logls 模式也全部记录（见 §2）。
2. **Seg（次要）：发现生产级 cache-sync 缺陷，已在 `1be2529` 修复并验证（§3.5）**。
   - 契约/顺序/布局正确：单帧（每帧新起进程）生产输出与“同一张 RGA 预处理图像”的标准 API 输出 **逐 bit 完全一致**（5/5 fixtures，det 与 proto 均 exact_fraction=1.0，见 `seg/prod_single_check.json`、`seg/single_rga_verify.json`）；输出 dims/dtype/bytes/scale/zp 正常，无全零、无 layout 错位。**lead 要求的 (c) 检查即此**：把 RGA 输出图另存后喂标准 API，CPU 参考与生产逐 bit 相同；另外转置 det 布局与参考 corr≈-0.007、BGR 交换明显更差、去 pad/stretch 也更差（`seg/debug_0139.json`）。
   - **高置信一致**：5 图 ≥0.25 31/34 匹配（框 max 7.5 px）；30 图新鲜验证 ≥0.25 158/169 匹配（93.5%，框 mean 1.36 px，mask IoU 0.962），≥0.5 94/96（97.9%，框 mean 0.98 px，mask IoU 0.968）——见 §3.2.1。
   - **但多帧连续推理时，第 1 帧之后（frame index ≥ 1）的 native FP16 输出会间歇性不一致**：与 fresh 单帧输出相比，dirty 帧只有约 0.66–0.79 的 FP16 word 完全相同（det 974,400 + proto 819,200 words），首帧永远干净。生产 as-run 5 帧序列仅 1/5 帧干净（仅首帧）；带 input dump 的早期 3×5 帧重复里 3/15 干净；单核 mask 0/1/2/4 各 10/10 干净，core 7（0+1+2）10 帧里 6 帧干净。
   - **根因定位到输入 cache sync**：`rknn_model.cpp` 的 `prepareInput()` 只在首帧 CPU `memset` 灰边后调用 `rknn_mem_sync(TO_DEVICE)`，**RGA `improcess` 写 input mem 之后没有调用 `rknn_mem_sync`**。在 RKNN 2.3.2 上，后续推理（多核更明显）会读到上一帧的 input cache line。**在复刻工具里于 RGA 之后补 `rknn_mem_sync(ctx, in_mem, RKNN_MEMORY_SYNC_FROM_DEVICE)`（或 `BIDIRECTIONAL`）后，clean 帧从 8/15 提升到 15/15（core 0），core 7 也是 15/15**。详见 §3。
   - 另：`rknn_api.h` 明确要求 CPU 读 `output_mem->virt_addr` 前调用 `rknn_mem_sync(..., FROM_DEVICE)`；生产 `run()` 原直接拷贝 output mem，修复时一并补上（本次实测中，仅补 output sync 不能修复；决定性的是 RGA 之后的 input sync）。
   - **修复落地（commit `1be2529`）**：`prepareInput()` 在 RGA `improcess` 后调用 `rknn_mem_sync(ctx_, in_mem_, RKNN_MEMORY_SYNC_BIDIRECTIONAL)`；`run()` 在 CPU 读每个 output mem 前调用 `rknn_mem_sync(ctx_, mem, RKNN_MEMORY_SYNC_FROM_DEVICE)`。板端用修复后源码重编 `prod_gate_seg` / `prod_gate_depth` 与 smoke，验证见 §3.5。
3. **RGA vs cv2 预处理的模型侧差异**：并非所有输出都“小差异”。seg 的 class score 与 prototype 很接近（score mean abs≈1e-5；proto rel_l2≤0.074、corr≥0.997），但 **box 回归对 RGA 的插值相位/色彩转换极敏感**：单帧干净路径下 raw box channel mean abs=1.74 px、rel_l2 最高 0.573、corr 最低 0.774；解码后高置信（≥0.25）检测 31/34 匹配、最大框差 7.5 px、mask IoU 均值 0.849；低置信（0.001–0.05）检测与框差异大。此前 seg 精度（57.07/47.26）是用 cv2 预处理测的，**不能直接假设生产 RGA 输入的 AP 与之相同**；建议修复 sync 后用 RGA 输入真实重跑一次 COCO seg AP（本次未做，见 §5）。
4. **生产 RGA 路径 seg COCO AP（300 图子集，2026-12-25，§3.6）**：
   - 16:9 **拉伸**协议：生产 RGA mask AP50 **50.46** vs 同 NV12 cv2+标准 API **50.84**（Δ −0.38）；bbox AP50 52.39 vs 53.15。RGA 损失很小；两者都低于 4:3 letterbox 协议的 57.07，差额来自输入几何（内区 640×360 vs 640×480）。
   - 16:9 **中心裁剪**模拟（保持物体像素尺度、裁剪 GT 1983 标注）：生产 RGA mask AP50 **54.04** vs cv2 **55.58**（Δ **−1.54**）；bbox AP50 57.26 vs 58.13（Δ −0.87）。**两者都低于 56.07 门槛** → 生产 16:9 帧的 seg 精度有风险；真实机器人 16:9 帧仍未采集/未测，当前 57.07 只适用于 4:3 letterbox 协议。
   - 16:9→**4:3 中心裁剪**缓解方案（裁剪 GT 1781 标注，内区 640×480）：生产 RGA mask AP50 **55.50** vs cv2 **56.80**（Δ −1.30）；同 GT 的 bbox AP50 比“16:9 直接 letterbox”高 **+3.0**（生产 56.17→59.28、cv2 57.35→60.34），代价是丢左右各 12.5% 视场（16:9 GT 标注 ~10% 落入裁剪区外）。是否采用需 owner 决定（或 16:9 数据重训/校准）。
5. **修复后复测（2026-12-24 23:37–23:42）**：depth 654/654 帧生产 gate 重跑仍 **PASS**（median δ1 0.79839、AbsRel 14.841%，与修复前完全一致）；seg 连续多帧 **core0 15/15、core7 15/15 逐 bit 干净**（修复前 8/15 与 6/10）；`perception_board_smoke` 2+2 AUTO / 1+1 分核均 60/60、0 丢帧/超时/过期，system p95 64.3 / 64.1 ms。详见 §3.5。

> 生产代码已按上述修复落地（commit `1be2529`）；本报告前段保留发现时的原始证据，修复后的验证见 §3.5。

## 1. 环境与模型

| 项 | 值 |
|---|---|
| depth 模型 | `/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn` |
| depth SHA256 | `5b12e541edcdbf2431a8cac53bf4a9a407601b5739c310434e78e380eb4751ca` |
| depth input / output | NHWC UINT8 [1,480,640,3]；INT8 native [1,480,640,1]；scale `0.0749190301`，zp `-128` |
| seg 模型 | `/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn` |
| seg SHA256 | `51be89fef0a11fa15573f381e7b52f3b6231e3f614f3daa768efdcd78cad9beb` |
| seg input / outputs | UINT8 NHWC 640×640；FP16 det [1,116,8400] + proto native NHWC [1,160,160,32] |
| 板端 runtime | RKNN 2.3.2（`/home/cat/.local/lib/librknnrt.so`）；RGA `rga_api version 1.10.1_[9]` |

构建（板端，`/home/cat/work/npu-bench/t19-av`）：

```bash
g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
  prod_gate/prod_gate_depth.cpp src/av/perception/model_executor.cpp \
  src/av/perception/model_output.cpp src/av/perception/rknn_model.cpp \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
  -o prod_gate/prod_gate_depth
# seg 同命令，换 prod_gate_seg.cpp 与输出名
```

所有 RKNN 运行都用 `flock /tmp/t19_npu.lock -c '<命令>'` 包住；depth 654 帧分 4 块（每块 162–164 帧，单块 run p50≈39 ms），seg 5 帧序列单次 <1 s。

## 2. Depth 生产路径 16:9 精度门

### 协议

1. NYU val 654 张 640×480 图像，中心裁剪 640×360（16:9），`cv2.resize` INTER_LINEAR 上采样到 1536×864 RGB（模拟 EIS 输出）。
2. 按 BT.601 limited range 整数公式转 NV12（与 `rga_letterbox_test.cpp` 的 `yuv_to_rgb` 互逆；2×2 色度平均），写 raw NV12（1,990,656 B/张）。
3. 板端 C++ `prod_gate_depth` 通过**生产** `make_default_model_executor_factory()` + `ModelSpec{kind=kDepth, input=640×480, InputMode::kStretch}` 逐帧 `prepareInput(FrameView)` + `run(out)`；RGA 从 1536×864 NV12 stretch 直写 RKNN 输入 mem（零拷贝），`run()` 拷贝 native INT8 输出。
4. Python 用 `(q - zp) * scale` 反量化，`resize_align_corners`（bilinear align_corners=True）从 640×480 逆变换到 640×360；GT 用同一裁剪；指标复用 `depth_matrix_eval_16x9.py` 的 `image_metrics`（raw / median / logls 三模式）。
5. 门槛按既定验收口径（README §depth 验收，median 对齐）：**δ1 ≥ 0.78、AbsRel ≤ 16%**。

### 结果（654/654 帧，0 失败）

| 路径 | raw δ1 | raw AbsRel | **median δ1** | **median AbsRel** | median RMSE | logls δ1 | logls AbsRel |
|---|---|---|---|---|---|---|---|
| **生产 RGA 路径** | 0.52674 | 29.729% | **0.79839** | **14.841%** | 0.55707 | 0.84733 | 12.695% |
| cv2 + 标准 API（同 NV12） | 0.55678 | 27.748% | 0.80343 | 14.697% | 0.55122 | 0.85221 | 12.507% |
| cv2 + 标准 API（原图，旧参考） | 0.57001 | 26.921% | 0.80351 | 14.707% | 0.55222 | 0.85238 | 12.502% |

- **与同 NV12 cv2 参考的 median 差**：δ1 **-0.00504**、AbsRel **+0.00145（+0.145 pp）**、RMSE **+0.00585**；与旧原图参考：δ1 **-0.00512**、AbsRel **+0.00134**、RMSE **+0.00485**。
- **门判定**：median δ1 0.79839 ≥ 0.78（PASS）；AbsRel 14.841% ≤ 16%（PASS）→ **PASS**。
- 生产输出契约：dtype int8、dims [1,480,640,1]、bytes 307200、scale 0.0749190301、zp -128；q∈[-117,112]，q=0 占比 ≤1.89%，反量化值 0.824–17.98 m，无 NaN/Inf。
- 生产路径逐帧耗时：prepare p50/p95 = **2.03/2.07 ms**；run p50/p95 = **39.16/39.54 ms**（max 78.42 ms；chunk 汇总见 `depth/prod_meta_*.jsonl` 与 `depth/logs/prod_depth_summary.log`）。
- 与同 NV12 cv2 参考的 raw 输出差（654 帧）：mean_abs 均值 **0.1208 m**、mean RMSE 0.1524 m、rel_l2 均值 **4.61%**、corr 均值 **0.9936**（min 0.9053）；max_abs 3.97 m 为个别 anchor 离群值（`depth/compare.json`）。
- 通道顺序对照（3 帧）：生产输出与 RGB 参考相关性均高于 BGR 交换参考（例：nyu_0001 rel_l2 4.00% vs 10.48%，corr 0.9958 vs 0.9780），**无 R/B 通道交换**（`depth/channel_check.json`）。
- depth 多帧一致性：对 nyu_0001/0008/0013，生产 654 帧序列输出与 fresh 单帧进程输出 **逐 bit 一致**（`depth/single_check/single_check.json`）。注意这只覆盖了 3 帧；同一 `run()` 代码缺 output sync，仍建议按 §3 一并修复。

### 复现命令（板端）

```bash
cd /home/cat/work/npu-bench/t19-av/prod_gate
python3 prod_gate_depth_prepare.py --out-dir /home/cat/work/npu-bench/t19-av/prod_gate/depth/nv12 \
  --list /home/cat/work/npu-bench/t19-av/prod_gate/depth/depth_list.txt \
  --meta /home/cat/work/npu-bench/t19-av/prod_gate/depth/depth_prepare.json
for k in 0 1 2 3; do
  start=$((k*164)); end=$(((k+1)*164)); [ $k -eq 3 ] && end=654
  flock /tmp/t19_npu.lock -c "cd /home/cat/work/npu-bench/t19-av && ./prod_gate/prod_gate_depth \
    --model /home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
    --list /home/cat/work/npu-bench/t19-av/prod_gate/depth/depth_list.txt \
    --out-dir /home/cat/work/npu-bench/t19-av/prod_gate/depth/prod_bins \
    --meta /home/cat/work/npu-bench/t19-av/prod_gate/depth/prod_meta_${k}.jsonl \
    --start $start --end $end"
done
python3 prod_gate_depth_eval.py --prepare-meta depth/depth_prepare.json --prod-dir depth/prod_bins \
  --prod-meta depth/prod_meta_0.jsonl depth/prod_meta_1.jsonl depth/prod_meta_2.jsonl depth/prod_meta_3.jsonl \
  --out depth/prod_metrics.json --per-image depth/prod_metrics_per_image.jsonl \
  --model /home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
  --ref-json depth/ref_eval16x9_int8.json
# 同 NV12 cv2 参考（2 块）+ 合并
flock /tmp/t19_npu.lock -c "python3 prod_gate_depth_ref.py ... --start 0 --end 327 --out depth/ref_nv12_chunk0.json --per-image depth/ref_nv12_per_image.jsonl --samples-dir depth/samples"
flock /tmp/t19_npu.lock -c "python3 prod_gate_depth_ref.py ... --start 327 --end 654 --out depth/ref_nv12_chunk1.json --per-image depth/ref_nv12_per_image.jsonl"
python3 prod_gate_depth_compare.py --prod-per-image depth/prod_metrics_per_image.jsonl \
  --ref-per-image depth/ref_nv12_per_image.jsonl --prod-metrics depth/prod_metrics.json --out depth/compare.json
```

（完整脚本参数见 `prod_gate_depth_prepare.py` / `prod_gate_depth_eval.py` / `prod_gate_depth_ref.py` / `prod_gate_depth_compare.py`；模型路径/SHA 见 §1。）

## 3. Seg 生产路径一致性

### Fixtures 与协议

- 5 个 1536×864 NV12：既有 `/home/cat/work/npu-bench/nyu_1536x864.nv12` + 4 个 COCO val2017 图像 resize 到 1536×864 后按同一 BT.601 limited 公式转 NV12（`000000000139`、`000000001000`、`000000001761`、`000000012576`）。
- **生产路径**：板端 `prod_gate_seg` 调用生产 `RknnModelExecutor`（`kind=kSeg`, input 640×640, `InputMode::kLetterbox`, letterbox_value 114, core_mask 0）：RGA NV12→RGB888 letterbox 直写 RKNN 输入 mem（1536×864→内区 640×360，pad_top=140，左 0），native FP16 输出拷贝。
- **参考路径**：同一 NV12 → `cv2.cvtColor(..., COLOR_YUV2RGB_NV12)` → `cv2.resize` 到 640×360 + 灰边 114（letterbox 同几何）→ `rknn_ctypes` 标准 API（want_float）→ 同一 Python 后处理 `eval_seg_board.postprocess`（conf 0.001、class-aware NMS IoU 0.7、max_det 300、mask 阈值 0）。
- 生产原型 NHWC `[1,160,160,32]` 按契约 `transpose(2,0,1)` 后与参考 NCHW `[1,32,160,160]` 对比；det 直接 `[1,116,8400]`。

### 3.1 契约/顺序正确性（单帧，每帧新进程）

- **5/5 fixtures 生产 `RknnModelExecutor` 单帧 det/proto 与标准 API（喂入同一张 RGA 预处理 RGB 图）逐 bit 相同**（`seg/prod_single_check.json`：exact=true；`seg/single_rga_verify.json`：exact_fraction=1.0，finite max_abs=0）。
- 生产输出元数据检查：2 个 tensor；dims [1,116,8400] / [1,160,160,32]；dtype fp16；bytes 1,948,800 / 1,638,400；scale 1.0、zp 0；contract_ok=true。
- 无数值全零：det/proto 的 prod_zero_frac_max 0.688 / 0.00013（det 的零主要是 80 类 score 的稀疏输出，与参考一致）；无 layout 错位。
- det 的 box 通道存在模型自身产生的 inf/NaN（标准 API 同样存在）：5 个 fixture 合计 prod 20 个 nonfinite vs ref 46 个；后处理会过滤掉非有限 box 的 anchor，不是生产独有现象。

### 3.2 单帧干净路径：RGA vs cv2 预处理差异（同一 NV12）

| 指标 | 值 |
|---|---|
| prod / ref detections | 1148 / 1177 |
| 匹配（class-aware, IoU≥0.5） | 941（prod 82.0%，ref 80.0%）；unmatched 207 / 236 |
| 匹配框最大/平均绝对坐标差 | 444.0 px / 4.31 px |
| 最大分数差 | 0.2108 |
| mask IoU 均值 / 最小 | **0.8490** / 0.2427 |
| mask 差异像素均值 | 0.245% |
| raw box channel（mean abs / rel_l2 max / corr min） | 1.74 px / 0.5729 / 0.7742 |
| raw class score（mean abs / max abs / rel_l2 max） | 9.87e-6 / 0.750 / 0.3465（离群 anchor） |
| raw coeff（mean abs / rel_l2 max / corr min） | 0.0287 / 0.0572 / 0.9983 |
| proto（mean abs / rel_l2 max / corr min） | 0.0235 / 0.0736 / 0.9968 |

高分阈值分层（单帧干净路径，prod vs ref）：

| score 阈值 | prod / ref 数量 | 匹配 | 匹配框最大差 | 最大分数差 |
|---|---|---|---|---|
| ≥0.25 | 34 / 32 | 31 | 7.5 px | 0.134 |
| ≥0.1 | 65 / 61 | 58 | 13.65 px | 0.211 |
| ≥0.05 | 103 / 92 | 87 | 90.3 px | 0.211 |
| ≥0.01 | 264 / 271 | 232 | 358.2 px | 0.211 |

分 fixture（单帧干净）：

| fixture | prod/ref dets | matched | mask IoU mean |
|---|---|---|---|
| nyu_1536x864 | 148 / 154 | 126 | 0.8865 |
| coco_000000000139 | 300 / 300 | 241 | 0.8202 |
| coco_000000001000 | 300 / 300 | 247 | 0.8376 |
| coco_000000001761 | 100 / 123 | 78 | 0.8427 |
| coco_000000012576 | 300 / 300 | 249 | 0.8578 |

结论：RGA vs cv2 的输入像素差为 inner MAD≈2.7/255、NCC≈0.994（`seg/logs/rga_letterbox_test_0139.log`）。class score/prototype 基本一致；**box 回归对输入重采样极敏感**，低置信检测的框和掩码差异明显，而高置信检测基本一致。这是真实模型敏感性，不是生产 layout/顺序错误（见 3.1 逐 bit 一致性）。

### 3.2.1 30 图高置信一致性（≥0.25 / ≥0.5）

为排除低阈值边界噪声，取 COCO val2017 前 30 张 → 1536×864 NV12（同协议），用**已加 input `FROM_DEVICE` sync 修复的生产路径复刻**（否则会命中 §3.3 的多帧 cache 缺陷；见下）vs 同 NV12 的 cv2+标准 API 参考；conf=0.25 解码（class-aware NMS 0.7、max_det 300、mask 阈值 0），再按 score 阈值过滤。30 图耗时约 5.9 s（CPU 对比）。

| score 阈值 | prod / ref | 匹配 (IoU≥0.5) | unmatched | 框 max / mean | score max / mean | mask IoU mean / min | mask 差异像素 |
|---|---|---|---|---|---|---|---|
| **≥0.25** | 169 / 170 | **158**（prod 93.5%，ref 92.9%） | 11 / 12 | 45.0 px / **1.36 px** | 0.182 / **0.0266** | **0.962** / 0.749 | 0.155% |
| **≥0.5** | 96 / 96 | **94**（prod 97.9%，ref 97.9%） | 2 / 2 | 45.0 px / **0.98 px** | 0.134 / **0.0130** | **0.968** / 0.749 | 0.136% |

结论：**高置信检测一致**（≥0.5 匹配率 97.9%，框平均差 <1 px，mask IoU 0.968）；残余差异集中在低阈值（0.001–0.05）边界与个别高置信但 RGA/cv2 边缘插值敏感的框（30 图里最大 45 px）。**这不是 mAP**（未计算 COCO GT AP），但足以支撑“生产路径无 layout/顺序 bug、高置信输出一致”的结论。

### 3.3 多帧生产 as-run：发现 cache sync 缺陷（高优）

5 帧连续序列（同一 context）生产输出 vs cv2 参考：

| 指标 | 值 |
|---|---|
| prod / ref detections | 1314 / 1177 |
| 匹配（IoU≥0.5） | 884（prod 67.3%，ref 75.1%）；unmatched 430 / 293 |
| 框最大/平均差 | 250.2 px / 5.79 px |
| 最大分数差 | 0.2195 |
| mask IoU 均值 / 最小 | 0.8151 / 0.2015 |
| raw box（mean abs / rel_l2 max / corr min） | 4.41 / 0.679 / 0.719 |
| raw coeff（mean abs / rel_l2 max / corr min） | 0.0675 / 0.312 / 0.948 |
| proto（mean abs / rel_l2 max / corr min） | 0.0540 / 0.451 / 0.962 |

分 fixture：nyu 148/154（frame 0 干净）、0139 300/300（matched 231，IoU 0.791）、1000 300/300（matched 230，0.816）、1761 **266/123**（matched 73，0.794）、12576 300/300（matched 224，0.788）。

#### 缺陷证据

- 以 fresh 单帧输出为基准（该单帧已与标准 API 同图逐 bit 验证），5 帧序列中 **frame 0 永远 exact，frame ≥1 经常 dirty**：dirty 帧只有约 0.66–0.79 的 FP16 word 相同（det 974,400 + proto 819,200 words）。dirty 帧的整个 coeff 区（8400/8400 条 64B cache line）几乎都变了，box 区约 97% line 变化，score 区仅约 4.6% line 变化；不是“上一帧 output cache line 残留”（dirty line 与上一帧值几乎不相等，<2%），而是 **NPU 实际输入不同** 导致的一次新的、有效但错误的计算。
- 在完全相同输入文件、相同 RGA 输入 dump（CPU 可见逐字节相同）下重复，首帧 clean、后续 dirty；同一进程内连续跑同一帧则逐 bit 相同（无每帧随机性）。
- 换 RGA 源为 dma-buf（CPU memcpy + `rknn_mem_sync(TO_DEVICE)`）不修复：core0 3/15→7/15、core7 9/15→8/15 clean（`seg/src_check/src_check.json`）。说明不是 NV12 源 buffer 的 CPU cache 问题。
- 多核更敏感：单核 mask 0/1/2/4 各 10/10 clean；core 7（0+1+2 全核）10 帧里 6 帧 clean（`seg/core_repeat/repeat.json`）。AUTO 核在不同次运行中也会出现 dirty（例如 as-run 5 帧 4 帧 dirty）。
- 在 RGA 前/后 sleep 0/2/10 ms：无稳定改善（`seg/sleep_after.json` 等），排除 RGA 未完成/异步 race。
- 显式固定 border fill 方式（memset+sync / imfill）在单帧时均与标准 API 同图逐 bit 一致；多帧问题与 border fill 无关（`seg/logs/fill_modes.log`）。
- 尝试过的 sync（每配置 3 次 × 5 帧 = 15 帧；`sync_mode_check` 在 RGA 后对 input 做不同 sync 模式，无 input dump；`sync_repeat` 是早期版本，含 input dump 且额外试了 output sync）：

**`seg/sync_mode_check/sync_mode.json`（core 0）**

| RGA 后 input sync | clean frames |
|---|---|
| 无 | 8/15 |
| `TO_DEVICE` | 10/15 |
| **`FROM_DEVICE`** | **15/15** |
| **`BIDIRECTIONAL`** | **15/15** |

**`seg/core7_mode2/sync_mode.json`（core 7）**

| RGA 后 input sync | clean frames |
|---|---|
| **`FROM_DEVICE`** | **15/15** |

**`seg/sync_repeat/repeat.json`（早期实验，含 input dump；只作对照）**

| 配置 | clean frames |
|---|---|
| 无 sync（base） | 3/15 |
| input `TO_DEVICE` | 3/15 |
| output `FROM_DEVICE`（只在读 output 前 sync） | 3/15 |
| input `TO_DEVICE` + output `FROM_DEVICE` | 6/15 |

> 一次运行内 clean 帧数会随 cache/进程状态波动（例如无 sync 在不同批次为 3/15、8/15；AUTO 核另一次 10/10 clean），但 **RGA 后 input `FROM_DEVICE`/`BIDIRECTIONAL` 在两次独立实验里均为 15/15**。

#### 根因与修复建议

- `app/src/robot_webrtc/src/av/perception/rknn_model.cpp` 的 `prepareInput()`：首帧 CPU `memset(in_mem_->virt_addr, 114, ...)` 后调用了 `rknn_mem_sync(ctx_, in_mem_, RKNN_MEMORY_SYNC_TO_DEVICE)`；随后每帧的 `improcess()` 把图像写进 input mem，但**写完后没有任何 `rknn_mem_sync`**。RKNN 2.3.2 在零拷贝 input mem 被 RGA 再次改写后，后续 `rknn_run` 可读到旧的 input cache line。
- **已在复刻工具中验证修复**：在 `improcess` 成功之后、`run()` 之前加：
```cpp
rknn_mem_sync(ctx_, in_mem_, RKNN_MEMORY_SYNC_FROM_DEVICE);  // 或 BIDIRECTIONAL
```
  core 0 与 core 7 都能 15/15 帧与 fresh 单帧输出逐 bit 一致。`prepareInput` 应无条件在每帧 RGA 后调用（不只是首帧）。
- 另按 `rknn_api.h` 第 81–89 行：CPU 直接访问 `output_mem->virt_addr` 前必须 `rknn_mem_sync(ctx, mem, RKNN_MEMORY_SYNC_FROM_DEVICE)`。`run()` 现在直接 `mem->virt_addr` 拷贝，建议同时补上（本次测试中 input sync 是决定性修复，但 output 侧同样违反 API 约定，存在风险）。
- 该缺陷属于**共享 executor 代码**；depth 3 帧单/多帧测试未复现，但同一 `run()` 代码同样缺少 output sync，建议统一修复后重跑 depth gate + board smoke。
- 本次未修改 `app/src/robot_webrtc`（按要求）；以上修复与复刻验证均在 `tools/npu/yolo26/prod_gate_*`。

### 3.4 复现命令（板端）

```bash
cd /home/cat/work/npu-bench/t19-av/prod_gate
python3 prod_gate_seg_prepare.py --out-dir seg/nv12 --list seg/seg_list.txt --meta seg/seg_sources.json \
  --existing /home/cat/work/npu-bench/nyu_1536x864.nv12 --coco-dir /home/cat/work/npu-bench/val2017 \
  --coco 000000000139.jpg 000000001000.jpg 000000001761.jpg 000000012576.jpg
# 生产 5 帧序列（AUTO core）
flock /tmp/t19_npu.lock -c "cd /home/cat/work/npu-bench/t19-av && ./prod_gate/prod_gate_seg \
  --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn \
  --list /home/cat/work/npu-bench/t19-av/prod_gate/seg/seg_list.txt \
  --out-dir /home/cat/work/npu-bench/t19-av/prod_gate/seg/prod_bins \
  --meta /home/cat/work/npu-bench/t19-av/prod_gate/seg/prod_meta.jsonl"
# 同 NV12 cv2 参考（标准 API，5 帧）
flock /tmp/t19_npu.lock -c "cd /home/cat/work/npu-bench/t19-av/prod_gate && python3 prod_gate_seg_ref.py \
  --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn --list seg/seg_list.txt \
  --out-dir seg/ref_outs --meta seg/ref_meta.json"
# 对比（CPU）
python3 prod_gate_seg_eval.py --list seg/seg_list.txt --prod-dir seg/prod_bins --prod-meta seg/prod_meta.jsonl \
  --ref-dir seg/ref_outs --ref-meta seg/ref_meta.json --out seg/compare_multi.json \
  --samples seg/samples_multi.json --label production_multiframe_as_run
# 单帧 clean 验证 / 修复实验
python3 prod_gate_seg_prod_single_check.py --bin ./prod_gate_seg --cwd /home/cat/work/npu-bench/t19-av/prod_gate \
  --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn --list seg/seg_list.txt \
  --single-dir seg/single_rga --work-root seg/prod_single --out seg/prod_single_check.json
python3 prod_gate_seg_sync_mode_check.py --bin ./prod_gate_seq_dump --cwd /home/cat/work/npu-bench/t19-av/prod_gate \
  --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn --list seg/seg_list.txt \
  --work-root seg/sync_mode_check --single-dir seg/single_rga --reps 3 --modes 0,1,2,3 \
  --out seg/sync_mode_check/sync_mode.json
# 30 图高置信：首先生成 30 张 COCO NV12 fixture，再跑修复后的复刻路径与 cv2 参考
python3 prod_gate_seg_highconf_eval.py --list seg30/list.txt --prod-dir seg30/prod_bins \
  --ref-dir seg30/ref_outs --ref-meta seg30/ref_meta.json --thresholds 0.25,0.5 \
  --out seg30/compare_highconf.json
```

（`prod_gate_seq_dump` 是对生产 `prepareInput/run` 调用序列的复刻工具，仅用于 cache/sync 诊断；单帧 clean 基线来自 `prod_gate_fill_mode` / `prod_gate_seg` 并已与标准 API 逐 bit 校验。）

### 3.5 修复落地与修复后验证（2026-12-24 23:37–23:42，commit `1be2529`）

**代码修改**（`app/src/robot_webrtc/src/av/perception/rknn_model.cpp`）：

- `prepareInput()`：RGA `improcess` 成功后调用 `rknn_mem_sync(ctx_, in_mem_, RKNN_MEMORY_SYNC_BIDIRECTIONAL)`，确保每帧 RGA 写入对 NPU 可见（首帧灰边 `TO_DEVICE` sync 仅覆盖 border fill）。
- `run()`：CPU 读取每个 output mem 前调用 `rknn_mem_sync(ctx_, mem, RKNN_MEMORY_SYNC_FROM_DEVICE)`，符合 `rknn_api.h` 约定；同步失败按错误返回。
- 板端以修复后源码重编 `prod_gate_depth`、`prod_gate_seg`（同一命令，`/home/cat/work/npu-bench/t19-av`）与 `perception_board_smoke`。

**验证 1：depth 654 帧生产 gate 重跑**（NV12 重新生成 654 张，4 块 164/164/164/162 帧）：

| 项 | 修复后 | 修复前 |
|---|---:|---:|
| median δ1 | **0.79839** | 0.79839 |
| median AbsRel | **14.841%** | 14.841% |
| median RMSE | 0.55707 | 0.55707 |
| prepare p50（4 块范围） | 1.94–2.08 ms | 1.94–2.08 ms |
| run p50 / p95（4 块范围） | 39.09–39.38 / 39.27–39.52 ms | 39.16 / 39.54 ms（总） |
| gate | **PASS**（654/654，0 失败） | PASS |

修复对 depth 精度无影响（指标逐位相同），输出契约不变（INT8 [1,480,640,1]，scale 0.0749190301，zp −128）。原始结果：`depth/prod_metrics_fixed.json`、`depth/prod_metrics_per_image_fixed.jsonl`（修复前版本保留为 `prod_metrics.json` / `prod_metrics_per_image.jsonl`）。

**验证 2：seg 连续多帧逐 bit 干净**（`prod_gate/seg_fixed/closure.json`，5 fixtures × 3 reps = 15 帧/核，与 fresh 单帧输出比较）：

| 核 | frames | clean_frames | det_clean | proto_clean | min_det_exact_frac | min_proto_exact_frac |
|---|---:|---:|---:|---:|---:|---:|
| core 0 | 15 | **15** | 15 | 15 | **1.0** | **1.0** |
| core 7（0+1+2） | 15 | **15** | 15 | 15 | **1.0** | **1.0** |

修复前同口径：core 0 8/15、core 7 6/10；修复后两核均 15/15，det/proto 全部逐 bit 一致。

**验证 3：`perception_board_smoke` 修复后复测**（真 RKNN/RGA、10 Hz、30 fps 源、6 s，JSON 归档 `results/raw/ablation/perception_smoke/final/f3b_*.json`）：

| 配置 | 完成帧 | 丢帧/超时/过期 | system p50 / p95 | model_max p95 | seg run p50/p95 | depth run p50/p95 |
|---|---:|---|---:|---:|---:|---:|
| 2+2 AUTO | 60/60 | 0/0/0 | 62.67 / **64.32 ms** | 64.17 | 59.90 / 60.77 ms | 39.92 / 40.33 ms |
| 1+1 分核（seg core2 / depth core0） | 60/60 | 0/0/0 | 62.90 / **64.14 ms** | 63.96 | 59.54 / 60.21 ms | 38.86 / 39.68 ms |

同晚第一次复测（f3）出现一次全模型同时变慢的瞬时抖动（2+2 p95 105.4 ms、1+1 depth run p50 70.8 ms），重跑后消失；后查明是 **worker 线程落在 A55**（见 `perception_stage_smoke.md` §6；未绑核时同一配置在 39/69 ms 两档间跳）。f3b 与之后的 f8/f10（显式绑 A76）为干净结果；AV 节点默认已 `worker_cpus={4,5,6,7}`/`control_cpus={0,1,2,3}`。

**验证 4：优化 seg 后处理接入 pool 后的端到端**（`bench_rknn_opt pool`，`--post both`，`--seg-mask-mode model --seg-threads 4 --seg-affinity a76 --seg-simd 1 --seg-fast-bilinear 1 --seg-reuse 1`，10 s，window 4，`--dup 0`）：

| 配置 | e2e p50 / p95 | seg post p50 / p95 | depth post p50 / p95 | 丢帧 |
|---|---:|---:|---:|---:|
| 2+2 AUTO（轮 1 / 轮 2） | 59.65 / 64.02 ms（轮 2 63.23 / 105.26 ms） | 2.88 / 2.99 ms | 4.54 / 4.57 ms | 0 / 0 |
| 1+1 分核（轮 1 / 轮 2） | 60.16 / 77.57 ms（轮 2 63.95 / 68.64 ms） | 2.87 / 2.97 ms | 4.55 / 4.57 ms | 0 / 0 |

**仍未做**：真实 16:9 裁剪协议的 AP（板端在解码阶段失联，见 §3.6）；在完整 AV 节点中跑真实帧流（板端相机 `/dev/video11` 当前缺失，见票 19 收口状态；节点本身已构建并以 `capture_enabled=false` 启动验证，见 §3.7）。

### 3.6 生产 RGA 路径 seg COCO AP（300 图子集；拉伸 / 16:9 裁剪 / 4:3 中心裁剪三种协议）

为量化 RGA 生产路径相对评测口径的精度差，用 COCO val2017 子集 300 图（`instances_val2017_subset300.json`，2148 标注）按与 §2/§3 相同的 16:9 拉伸 NV12 协议（4:3 原图 `cv2.resize` 到 1536×864 → NV12 → 生产 `prod_gate_seg` 或 cv2+标准 API 参考），解码用 `eval_seg_board.postprocess`（conf 0.001、class-aware NMS 0.7、max_det 300、mask>0），坐标直接映射回原图（原图→1536×864→640×360 与 640×360→原图的组合等价于 `lb=(640,360,0,140)`）。COCOeval 用 `seg_matrix_coco_eval.py`（venv `rknn232-venv`）。

| 路径 | dets | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP | bbox AP75 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 生产 RGA（1536×864 NV12 → RGA letterbox → RKNN 零拷贝） | 48,933 | **50.46** | 31.81 | 34.00 | 52.39 | 36.66 | 39.29 |
| cv2 + 标准 API（同一 NV12，cv2 letterbox 到 640×640） | 49,339 | **50.84** | 32.35 | 34.91 | 53.15 | 37.49 | 40.83 |
| Δ（生产 − 参考） | −406 | **−0.38** | −0.54 | −0.91 | −0.76 | −0.83 | −1.54 |
| 4:3 letterbox 协议（seg_matrix FP16 基线，输入几何不同） | — | 57.07 | 36.77 | 40.21 | 60.06 | 42.95 | 46.92 |

（4:3 协议列引自 `seg_matrix.md` 的 n-seg FP16 基线，仅用于说明输入几何差异。）

- **RGA vs cv2 同输入**：mask AP50 仅差 **−0.38**（AP −0.54、AP75 −0.91），bbox AP50 −0.76；生产 RGA 预处理不是精度瓶颈。
- **输入几何影响远大于 RGA**：16:9 拉伸协议（内区 640×360）比 4:3 letterbox 协议（内区 640×480）低约 **6.6 mask AP50**；4:3 原图被拉伸成 16:9 会压缩物体 25%，该数字不能直接当作真实 16:9 相机帧的 AP。16:9 中心裁剪模拟（无拉伸、同物体像素尺度）得到 54.04（生产）/55.58（cv2），见下。
- **真实 16:9 帧的公平模拟（16:9 中心裁剪、保持物体像素尺度）**：每张 COCO 图取最大居中 16:9 矩形（不缩放，如 640×480→640×360），裁剪 GT（300 图、1983 标注，mask/bbox 重算），均匀上采样到 1536×864 NV12，再跑生产/参考路径（`seg300_crop_16x9.py` 生成 GT/NV12；板端 `prod_gate/seg300crop/`）。

| 路径（16:9 中心裁剪协议） | dets | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP | bbox AP75 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 生产 RGA | 45,325 | **54.04** | 35.26 | 37.82 | 57.26 | 41.17 | 44.08 |
| cv2 + 标准 API（同一 NV12） | 45,944 | **55.58** | 35.84 | 38.78 | 58.13 | 41.60 | 44.33 |
| Δ（生产 − 参考） | −619 | **−1.54** | −0.58 | −0.96 | −0.87 | −0.43 | −0.25 |

（299/300 张有预测；1 张无检测。GT 的 1983 标注与 4:3 全图协议 2148 标注不同，不能与 57.07 直接做同集比较。）

- **对票 19 精度门槛的含义**：在 16:9 裁剪模拟下，生产 RGA 路径 mask AP50 54.04、cv2 参考 55.58，均低于 56.07 门槛；RGA 相对 cv2 的损失从拉伸协议的 0.38 增大到 1.54（裁剪图物体尺度 1:1，插值差异更敏感）。真实 16:9 机器人帧仍未采集/未标注，因此**不能确认 seg 候选在 16:9 部署帧上满足 ≥56.07**；4:3 协议的 57.07 只证明模型在 4:3 letterbox 协议下达标。
- 说明：裁剪模拟的评测集与 4:3 协议不同（物体被裁掉一部分、边缘物体不完整），54.04/55.58 不是与 57.07 严格同集的数字，但它是目前最接近 16:9 相机帧的量化证据。

#### 3.6.1 缓解方案实测：16:9 帧 → 4:3 中心裁剪 → letterbox（内区 640×480）

把 16:9 相机帧先裁成 4:3 再 letterbox（模型内区回到 640×480，与 4:3 评测协议同几何）可以恢复物体尺度，代价是丢失左右各 12.5% 的视场。按同一协议模拟（`seg300_crop43_16x9.py`）：COCO 原图 → 16:9 中心裁剪（模拟相机帧）→ 4:3 中心裁剪 → 上采样到 1152×864 NV12，再跑生产 `prod_gate_seg`（`--src-w 1152 --src-h 864`）与 cv2 参考 `prod_gate_seg_ref.py`（`--src-w 1152 --src-h 864`）；裁剪 GT（300 图、1781 标注，相对 16:9 GT 的 1983 标注少 ~10%）在 `1152×864` 坐标系。解码 `lb=(640,480,0,80)`。

| 路径（16:9→4:3 中心裁剪协议，GT 1781 标注） | dets | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP | bbox AP75 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 生产 RGA | 43,989 | **55.50** | 36.79 | 40.17 | 59.28 | 42.86 | 46.06 |
| cv2 + 标准 API | 44,020 | **56.80** | 37.70 | 41.45 | 60.34 | 43.53 | 46.41 |
| Δ（生产 − 参考） | −31 | **−1.30** | −0.91 | −1.28 | −1.06 | −0.67 | −0.35 |

同 GT 的 bbox 对照（把当前 16:9 letterbox 的预测框映射进 4:3 裁剪 GT 坐标系；`seg300_remap_to_crop43.py`，丢弃裁剪区外 7,986/8,081 个框）：

| 预处理 | 生产 RGA bbox AP50 | cv2 参考 bbox AP50 |
|---|---:|---:|
| 16:9 帧直接 letterbox（内区 640×360，丢 25% 水平视场外的框） | 56.17 | 57.35 |
| 16:9→4:3 中心裁剪后 letterbox（内区 640×480） | **59.28** | **60.34** |
| Δ | **+3.11** | **+2.99** |

- **结论**：4:3 中心裁剪把模型看到的内区从 640×360 提升到 640×480，同一份中央区域 GT 上 bbox AP50 提升约 **+3.0**（生产 56.17→59.28；cv2 57.35→60.34）；在 4:3 裁剪协议下 cv2 参考 mask AP50 56.80（≥56.07），生产 RGA 55.50（仍略低于门槛，RGA 相对 cv2 损失约 1.3 AP50）。代价：丢左右各 12.5% 视场，16:9 GT 的 1983 标注中约 10% 落入裁剪区外；**裁剪协议与 4:3 全图协议（57.07）GT 不同，不能直接比较**。
- **给 owner 的选项**：（a）接受 25% 水平 FOV 损失，部署时对 16:9 帧先做 4:3 中心裁剪再 letterbox（生产 RGA 55.50 / cv2 56.80，仍受 RGA 插值差影响）；（b）用 16:9 相机域数据重训/校准 seg；（c）维持 16:9 直接 letterbox 并实测真实帧后再决定；（d）增大输入尺寸（如 768/960）以缓解 0.75× 缩放（需重导出/重测，未做）。
- 说明：以上均为 COCO 域模拟（无真实机器人 16:9 帧）；RGA 与 cv2 的 1.3 AP50 差来自插值/色度采样差异，非 layout/顺序问题（§3.1 单帧逐 bit 一致）。

结果文件：`results/raw/ablation/prod_gate/seg300/{prod_rga_metrics.json,ref_cv2_metrics.json}`、`seg300crop/{prod_metrics.json,ref_metrics.json}`、`seg300crop43/{prod_metrics.json,ref_metrics.json,mapped_letterbox_prod.json.metrics.json,mapped_letterbox_ref.json.metrics.json}`；脚本 `prod_gate_seg_ap_eval.py`、`seg300_crop_16x9.py`、`seg300_crop43_16x9.py`、`seg300_remap_to_crop43.py`。

### 3.7 AV 节点板端构建与启动（2026-12-25）

- 工作树 `app/src/robot_webrtc` 同步到板端 `/home/cat/work/robot-webrtc-t09-app`，`colcon build --packages-select robot_webrtc --cmake-target robot_webrtc_av`（RKNN 2.3.2 `/home/cat/.local`、RGA `/usr/include/rga`、libdatachannel 0.24）编译通过；`cmake --install` 更新安装。
- `robot_webrtc_av --ros-args -p capture_enabled:=false -p perception_enabled:=true -p perception_seg_model:=… -p perception_depth_model:=… -p perception_depth_input_width:=640 -p perception_depth_input_height:=480 -p perception_seg_workers:=2 -p perception_depth_workers:=2` 启动成功：日志 `perception: seg=… depth=… target_fps=10.0 stride=3 workers=2+2 ring=4 window=4`、`optional dependencies: rknn=found mpp=found rga=found …`；`PerceptionStage::start()` 加载 4 个 RKNN context（RSS ~143 MB、25 线程），无崩溃。
- 因 `/dev/video11` 缺失（仅 `video-dec0`/`video-enc0`，rkaiq_3A 未运行）未跑真实帧流；诊断主题 `/diagnostics` 的 `perception.*` 键未逐项抓取（节点无帧时诊断已发布但本次未保存）。

## 4. 产物与文件索引

结果目录：`tools/npu/yolo26/results/raw/ablation/prod_gate/`（原始 JSON/日志，均从板端 `/home/cat/work/npu-bench/t19-av/prod_gate/` 归档）

| 文件 | 内容 |
|---|---|
| [depth/prod_metrics.json](../raw/ablation/prod_gate/depth/prod_metrics.json) | 654 帧生产 depth 三模式指标、时序、输出统计、gate、旧参考对比（修复前） |
| [depth/prod_metrics_fixed.json](../raw/ablation/prod_gate/depth/prod_metrics_fixed.json) | 修复 `1be2529` 后 654 帧重跑结果（指标逐位相同，gate PASS） |
| [depth/prod_metrics_per_image_fixed.jsonl](../raw/ablation/prod_gate/depth/prod_metrics_per_image_fixed.jsonl) | 修复后 654 帧逐图指标 |
| [depth/compare.json](../raw/ablation/prod_gate/depth/compare.json) | 生产 vs 同 NV12 cv2 参考、逐图 d1 差统计、raw 输出差、gate |
| [depth/prod_metrics_per_image.jsonl](../raw/ablation/prod_gate/depth/prod_metrics_per_image.jsonl) | 654 帧逐图指标 |
| [depth/ref_nv12_per_image.jsonl](../raw/ablation/prod_gate/depth/ref_nv12_per_image.jsonl) | 同 NV12 cv2 参考逐图指标 + 与生产 raw 输出差 |
| [depth/prod_meta_*.jsonl](../raw/ablation/prod_gate/depth/) | 654 帧生产输出契约/时序/q 统计 |
| [depth/prod_depth_summary.log](../raw/ablation/prod_gate/depth/logs/prod_depth_summary.log) | 4 块运行汇总 |
| [depth/channel_check.json](../raw/ablation/prod_gate/depth/channel_check.json) | RGB vs BGR 通道顺序对照 |
| [depth/single_check.json](../raw/ablation/prod_gate/depth/single_check/single_check.json) | depth 多帧 vs 单帧逐 bit 一致性 |
| [depth/samples/depth_sample_nyu_0000.png](../raw/ablation/prod_gate/depth/samples/depth_sample_nyu_0000.png) | GT / 生产 / 同 NV12 cv2 / 差值 样本图 |
| [seg/compare_single.json](../raw/ablation/prod_gate/seg/compare_single.json) | 单帧 clean 生产 vs cv2 参考（契约、raw、解码、阈值分层） |
| [seg/compare_multi.json](../raw/ablation/prod_gate/seg/compare_multi.json) | 5 帧 as-run 生产 vs cv2 参考 |
| [seg/compare_30_highconf.json](../raw/ablation/prod_gate/seg/compare_30_highconf.json) | 30 图高置信（≥0.25/≥0.5）框/掩码一致性 |
| [seg/seg30_list.txt](../raw/ablation/prod_gate/seg/seg30_list.txt) / [seg/seg30_sources.json](../raw/ablation/prod_gate/seg/seg30_sources.json) | 30 图 fixture 列表与来源 |
| [seg/prod_single_check.json](../raw/ablation/prod_gate/seg/prod_single_check.json) | 生产单帧 vs 已验证 RGA 参考（5/5 逐 bit） |
| [seg/single_rga_verify.json](../raw/ablation/prod_gate/seg/single_rga_verify.json) | RGA 输入单帧 output vs 标准 API 逐 bit |
| [seg/sync_mode_check/sync_mode.json](../raw/ablation/prod_gate/seg/sync_mode_check/sync_mode.json) | input sync mode 0/1/2/3 的 clean 帧统计 |
| [seg/core7_mode2/sync_mode.json](../raw/ablation/prod_gate/seg/core7_mode2/sync_mode.json) | core 7 + input FROM_DEVICE = 15/15 clean |
| [seg/core_repeat/repeat.json](../raw/ablation/prod_gate/seg/core_repeat/repeat.json) | 分核 mask 重复统计 |
| [seg/src_check/src_check.json](../raw/ablation/prod_gate/seg/src_check/src_check.json) | dma-buf NV12 源对照 |
| [seg/debug_0139.json](../raw/ablation/prod_gate/seg/debug_0139.json) | 输入预处理候选假设对照（RGB/BGR/无 pad/stretch/layout） |
| [seg/logs/](../raw/ablation/prod_gate/seg/logs/) | 生产/参考/对比/fill/sync 诊断日志 |
| [seg_fixed/closure.json](../raw/ablation/prod_gate/seg_fixed/closure.json) | 修复后 core0 / core7 各 15/15 帧逐 bit 干净（det/proto exact_frac 1.0） |
| [seg300/prod_rga_metrics.json](../raw/ablation/prod_gate/seg300/prod_rga_metrics.json) | 300 图 16:9 拉伸协议生产 RGA 路径 COCO AP（mask AP50 50.46） |
| [seg300/ref_cv2_metrics.json](../raw/ablation/prod_gate/seg300/ref_cv2_metrics.json) | 同 NV12 cv2+标准 API 参考 COCO AP（mask AP50 50.84） |
| [seg300crop/prod_metrics.json](../raw/ablation/prod_gate/seg300crop/prod_metrics.json) | 16:9 中心裁剪协议生产 RGA COCO AP（mask AP50 54.04） |
| [seg300crop/ref_metrics.json](../raw/ablation/prod_gate/seg300crop/ref_metrics.json) | 16:9 中心裁剪协议 cv2+标准 API 参考 COCO AP（mask AP50 55.58） |
| [seg300crop43/prod_metrics.json](../raw/ablation/prod_gate/seg300crop43/prod_metrics.json) | 16:9→4:3 中心裁剪协议生产 RGA COCO AP（mask AP50 55.50） |
| [seg300crop43/ref_metrics.json](../raw/ablation/prod_gate/seg300crop43/ref_metrics.json) | 16:9→4:3 中心裁剪协议 cv2 参考 COCO AP（mask AP50 56.80） |
| [seg300crop43/mapped_letterbox_prod.json.metrics.json](../raw/ablation/prod_gate/seg300crop43/mapped_letterbox_prod.json.metrics.json) | 同 GT bbox 对照：16:9 直接 letterbox 生产框映射到裁剪 GT（bbox AP50 56.17） |
| [seg300crop43/mapped_letterbox_ref.json.metrics.json](../raw/ablation/prod_gate/seg300crop43/mapped_letterbox_ref.json.metrics.json) | 同上（cv2 参考，bbox AP50 57.35） |

脚本（均在 `tools/npu/yolo26/`）：`prod_gate_seg_ap_eval.py`、`seg300_crop_16x9.py`、`seg300_crop43_16x9.py`、`seg300_remap_to_crop43.py`、`prod_gate_nv12.py`、`prod_gate_depth_prepare.py`、`prod_gate_depth.cpp`、`prod_gate_depth_eval.py`、`prod_gate_depth_ref.py`、`prod_gate_depth_compare.py`、`prod_gate_depth_single_check.py`、`prod_gate_depth_channel_check.py`、`prod_gate_seg_prepare.py`、`prod_gate_seg.cpp`、`prod_gate_seg_ref.py`、`prod_gate_seg_eval.py`、`prod_gate_seg_prod_single_check.py`、`prod_gate_seg_single_verify.py`、`prod_gate_seg_highconf_eval.py`、`prod_gate_seq_dump.cpp`、`prod_gate_fill_mode.cpp`、`prod_gate_seg_debug.py`、`prod_gate_seg_sync_repeat.py`、`prod_gate_seg_core_repeat.py`、`prod_gate_seg_src_check.py`、`prod_gate_seg_sleep_check.py`、`prod_gate_seg_sync_mode_check.py`、`prod_gate_make_figures.py`。

## 5. 限制与后续

- seg 一致性覆盖 5 图多帧 as-run + 30 图高阈值 + 修复后 `seg_fixed` 逐 bit 复测；**已补 300 图 COCO AP**（§3.6）：16:9 拉伸协议生产 RGA mask AP50 50.46 vs cv2 50.84（Δ −0.38）；16:9 中心裁剪协议生产 54.04 vs cv2 55.58（Δ −1.54），**两者均低于 56.07 门槛**；16:9→4:3 中心裁剪缓解方案（§3.6.1）生产 55.50 / cv2 56.80，同时丢 25% 水平视场（同 GT bbox AP50 提升 +3.0）。真实机器人 16:9 帧仍未采集/标注，seg 在部署帧上的精度风险与预处理选择需 owner/票 20 决策。
- 修复已落地（commit `1be2529`）：`prepareInput()` 在 `improcess` 后补 input `rknn_mem_sync(..., BIDIRECTIONAL)`；`run()` 在 CPU 读 output mem 前补 `rknn_mem_sync(..., FROM_DEVICE)`。修复后已重跑 `perception_board_smoke`（f3b）、seg 多帧 closure 与 depth 654 gate（§3.5）。
- depth 654 gate 修复后复测通过且指标与修复前逐位相同；但 depth 的多帧 vs 单帧逐 bit 抽检未在修复后重跑（修复前 3 帧一致），如需更强证据可补跑 `prod_gate_depth_single_check.py`。
- 修复后尚未用真实 RGA 输入重跑 COCO GT seg AP；这是 seg 侧最大的剩余精度风险。
- 板端临时 NV12/中间 raw 输出已清理，只保留脚本、关键 JSON/日志/少量样本。