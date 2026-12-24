# seg-matrix：YOLO26 n/s/m seg FP16 / 纯 PTQ INT8 精度·延迟·内存矩阵（票 19）

**日期**：2026-12-24（Asia/Shanghai）  
**工作区**：`.agents/worktrees/ticket-19-av-perception`（分支 `ticket-19-av-perception`，未提交）  
**板端**：RK3588（lubancat，runtime 2.3.2，8 核），`/home/cat/work/npu-bench/t19-seg/`  
**转换**：vmware `/home/yang/rknn232-venv`（rknn-toolkit2 2.3.2、ultralytics 8.4.250、torch 2.4.0+cpu、onnx 1.16.1、onnxruntime 1.19.2）  
**权重**：Ultralytics assets v8.4.0，`yolo26n-seg.pt` / `yolo26s-seg.pt` / `yolo26m-seg.pt`（SHA 见 §6）

## 0. 结论（先看这里）

- **纯 PTQ INT8（w8a8 / normal / channel / auto_hybrid=False）在 seg 上全线不达精度门槛**：
  - n-seg 640（COCO128 校准）mask AP50 **47.26**，FP16 基线 **57.07**，掉 **9.81** 点；门槛 **56.07** → **FAIL −8.81**。
  - s-seg 640：FP16 65.28 → INT8 **52.63**（−12.65；门槛 64.28 → FAIL −11.65）。
  - m-seg 640：FP16 69.77 → INT8 **53.14**（−16.63；门槛 68.77 → FAIL −15.63）。
- **n-seg INT8 的延迟/内存不是问题**：single context core auto、120 runs、零拷贝 `rknn_run`：**p50 31.36 / p95 31.41 ms**（FP16 59.30 / 64.79 ms）；标准 API /proc RSS 增量 **37.5 MB**（HWM 37.4），`bench_rknn single` 进程 RSS 38.45 MB；RKNN weight/internal **3.20 / 6.53 MB**（FP16 5.87 / 21.40 MB）。10 Hz 模型段预算足够，**卡在精度**。
- **校准域/数量救不了**：COCO128 47.26、COCO32 48.09、NYU128 47.79、BGR-swap 47.11，全部远离 56.07；BGR-swap 略差说明 toolkit 校准图 RGB 顺序正常。
- **掉点来源是内部激活/权重量化，不是输出 scale**：把 FP16 预测框按 INT8 输出步长 2.8 px、分数按 0.00385 量化后，mask AP50 仍有 **56.97**（仅 −0.10）、bbox AP50 59.48（−0.58）；因此只把输出层保 FP16 的 hybrid 不会解决问题，需要敏感内部层 hybrid/L2/L3（CPU decode）或 QAT/重训。
- **当前候选（按本矩阵）**：n-seg FP16 640（mask AP50 57.07，single p50/p95 59.30/64.79 ms）满足精度与 10 Hz 模型段预算；one2one FP16 640 为 **57.67 / 59.77 / 59.99 ms**（AP50 +0.60，AP75 −1.24），可作为可选 head 模式。
- **512 / 480**：n-seg INT8 512 mask AP50 51.43（p95 23.17 ms）、480 48.15（p95 20.64 ms）；均低于 56.07，且 512/480 的 FP16 基线**未测**（无现成数据）。
- **one2one / L2 时间盒**：已打通 one2one **FP16** 导出（`nms=False` 才能保留 end2end 分支）+ 输出契约 + 300 图 AP（见 §5）；one2one **INT8**、L2/L3 raw-head CPU decode 未做。

## 1. 协议与环境

- 数据集：COCO val2017 随机子集 300 张（seed 0，2148 个标注），GT `instances_val2017_subset300.json`；图片 `/home/cat/work/npu-bench/val2017`，列表 `/home/cat/work/npu-bench/subset/image_list.txt`。
- 评测：COCOeval 默认 maxDets [1,10,100]；与票 01 基线相同后处理：conf 0.001、class-aware NMS IoU 0.7、max_det 300、mask logits > 0、letterbox 反变换。
- 延迟：`bench_rknn single`，core auto，warmup 10，runs 120，零拷贝 `rknn_run`；报 p50/p95。
- 内存：`bench_rknn single` 进程 RSS（VmRSS，含 runtime/模型）+ RKNN `mem`（weight/internal/dma_allocated）；n-seg FP16/INT8 另用标准 API + `/proc/self/status` 测 RSS 增量（`seg_matrix_rss.py`，50 runs）。
- 门槛：同规模 FP16 基线 mask AP50 −1 点 → n ≥56.07、s ≥64.28、m ≥68.77。
- 量化配置：`quantized_dtype='w8a8'`、`quantized_algorithm='normal'`、`quantized_method='channel'`、`auto_hybrid=False`、`mean=[0,0,0]`、`std=[255,255,255]`、`target_platform='rk3588'`、`optimization_level=3`、`rknn_batch_size=1`；全图 ONNX，无 tail.onnx/ORT。
- **INT8 输出契约**：全图 INT8 若保留 `output0 [1,116,8400]`，一个 int8 scale（~5 px）同时覆盖 boxes（0..640）和 scores（0..1），sigmoid 分数全部量化成 0（实测 max conf 0.0）。因此所有 INT8 检测 Concat 拆成 4 个输出：`boxes [1,4,A]`、`scores [1,80,A]`、`coeffs [1,32,A]`、`proto [1,32,P,P]`（A=8400@640；P=160@640）。拆分只去掉最后 Concat，卷积/DFL 解码仍在 NPU；拆分 ONNX 与原 output0 拼接等价（ORT max abs diff 0.0）。FP16 仍为 2 输出 `detections + prototypes`。

## 2. 精度矩阵（COCO val2017 subset300，300 图）

| 模型 | 输入 | 精度 | 校准 | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP | bbox AP75 | 门槛/判定 |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|---|
| YOLO26n-seg 640 FP16 (one2many, L1) | 640 | FP16 | —（无校准） | 57.07 | 36.77 | 40.21 | 60.06 | 42.95 | 46.92 | FP16 基线（与票 01 一致） |
| YOLO26n-seg 640 FP16 (one2one, topK CPU, 无 NMS) | 640 | FP16 | —（无校准） | 57.67 | 36.95 | 38.97 | 60.48 | 43.55 | 47.75 | one2one 头：AP50 +0.60，AP75 −1.24 |
| YOLO26n-seg 640 pure PTQ INT8 | 640 | INT8 | COCO128 640 | 47.26 | 29.36 | 32.21 | 48.41 | 29.21 | 31.65 | FAIL −8.81（门槛 56.07） |
| YOLO26n-seg 640 pure PTQ INT8 | 640 | INT8 | COCO32 640 | 48.09 | 30.40 | 32.96 | 49.06 | 29.99 | 32.75 | FAIL −7.98 |
| YOLO26n-seg 640 pure PTQ INT8 | 640 | INT8 | NYU128 640（室内） | 47.79 | 30.24 | 33.32 | 49.11 | 29.87 | 32.27 | FAIL −8.28 |
| YOLO26n-seg 640 pure PTQ INT8 | 640 | INT8 | COCO128 640 BGR-swap | 47.11 | 29.57 | 32.54 | 47.99 | 29.05 | 31.33 | FAIL −8.96（色序对照） |
| YOLO26n-seg 512 pure PTQ INT8 | 512 | INT8 | COCO128 512 | 51.43 | 31.78 | 34.15 | 53.40 | 34.00 | 36.05 | 低于 56.07；512 FP16 未测 |
| YOLO26n-seg 480 pure PTQ INT8 | 480 | INT8 | COCO128 480 | 48.15 | 30.36 | 33.77 | 50.18 | 31.21 | 33.28 | 低于 56.07；480 FP16 未测 |
| YOLO26s-seg 640 FP16 | 640 | FP16 | —（无校准） | 65.28 | 43.26 | 46.59 | 68.48 | 51.32 | 56.30 | s FP16 基线 |
| YOLO26s-seg 640 pure PTQ INT8 | 640 | INT8 | COCO128 640 | 52.63 | 32.31 | 34.87 | 52.28 | 31.76 | 34.28 | FAIL −11.65（门槛 64.28） |
| YOLO26m-seg 640 FP16 | 640 | FP16 | —（无校准） | 69.77 | 46.27 | 49.76 | 73.09 | 55.41 | 61.31 | m FP16 基线 |
| YOLO26m-seg 640 pure PTQ INT8 | 640 | INT8 | COCO128 640 | 53.14 | 31.26 | 32.17 | 54.41 | 30.77 | 32.48 | FAIL −15.63（门槛 68.77） |

说明：
- n-seg FP16 行的 AP 与票 01 历史值完全一致（57.07 / 36.77 / 40.21；bbox 60.06 / 42.95 / 46.92），确认本次评测脚本/后处理协议与基线一致。
- n-seg INT8 640 在 100 图子集上 mask AP50 54.46（同 100 图 FP16 历史 60.80），掉点从子集就存在，不是 300 图统计噪声。
- 512/480 的 FP16 基线未测（没有现成数据），表中只给 INT8；其 AP50 低于 n 640 的 56.07，仅作输入尺寸趋势参考。
- n-seg INT8 512/480 的校准图分别是 512/480 letterbox 的 COCO128（见 §4）。

## 3. 延迟 / 内存矩阵（single context，core auto，120 runs，零拷贝）

| 模型 | 精度 | 输入 | p50 (ms) | p95 (ms) | mean (ms) | bench RSS (MB) | weight/internal/dma (MB) | 标准 API RSS Δ / HWM Δ (MB) |
|---|---|---:|---:|---:|---:|---:|---|---|
| YOLO26n-seg 640 FP16 (one2many) | FP16 | 640 | 59.30 | 64.79 | 60.00 | 62.81 | 5.87 / 21.40 / 29.48 | 64.16 / 64.07 |
| YOLO26n-seg 640 FP16 (one2one) | FP16 | 640 | 59.77 | 59.99 | 59.50 | 62.80 | 5.87 / 21.40 / 29.47 | 未测（只记 bench RSS） |
| YOLO26n-seg 640 pure PTQ INT8 | INT8 | 640 | 31.36 | 31.41 | 31.07 | 38.45 | 3.20 / 6.53 / 11.60 | 37.53 / 37.44 |
| YOLO26n-seg 512 pure PTQ INT8 | INT8 | 512 | 21.65 | 23.17 | — | 30.55 | 3.06 / 4.18 / 9.02 | 未测（只记 bench RSS） |
| YOLO26n-seg 480 pure PTQ INT8 | INT8 | 480 | 18.94 | 20.64 | — | 29.71 | 3.03 / 4.39 / 9.19 | 未测（只记 bench RSS） |
| YOLO26s-seg 640 FP16 | FP16 | 640 | 108.95 | 114.47 | 110.25 | 112.07 | 21.24 / 41.37 / 65.31 | 未测（只记 bench RSS） |
| YOLO26s-seg 640 pure PTQ INT8 | INT8 | 640 | 57.88 | 62.28 | 57.11 | 58.72 | 10.93 / 10.52 / 23.52 | 未测（只记 bench RSS） |
| YOLO26m-seg 640 FP16 | FP16 | 640 | 301.01 | 337.01 | — | 206.02 | 47.60 / 85.20 / 136.50 | 未测（只记 bench RSS） |
| YOLO26m-seg 640 pure PTQ INT8 | INT8 | 640 | 125.59 | 125.88 | — | 91.44 | 24.17 / 18.23 / 45.11 | 未测（只记 bench RSS） |

说明：
- `bench RSS` 是 `bench_rknn single` 进程结束前 VmRSS，包含 runtime 与模型；不是纯模型增量。
- 标准 API RSS Δ = `after_runs - after_import`（`seg_matrix_rss.py`，50 runs）；HWM Δ = `hwm_after_runs - hwm_after_import`。n-seg FP16：Δ 64.16 MB / HWM Δ 64.07 MB；n-seg INT8：Δ 37.53 MB / HWM Δ 37.44 MB。
- 多模型 pair（seg+depth）内存/延迟属于票 19 调度子任务，不在本表；本表只为 seg single-context。
- 票 01 历史 n-seg FP16 640 基线为 59.0/63.2 ms（单 context 零拷贝）；本轮同模型复测 59.30/64.79 ms，差异为运行条件/120 runs 波动。

## 4. 校准域 / 校准数量 / 输入尺寸（n-seg INT8）

| 配置 | 校准集 | 校准图数 | mask AP50 | mask AP | single p50/p95 (ms) | 判定 |
|---|---|---:|---:|---:|---|---|
| COCO128 640 (默认) | calib_coco128_640_128 | 128 | 47.26 | 29.36 | 31.36 / 31.41 | FAIL −8.81 |
| COCO32 640 | calib_coco128_640_32 | 32 | 48.09 | 30.40 | 27.95 / 39.09 | FAIL −7.98 |
| NYU128 640 (室内) | calib_nyu_640_128 | 128 | 47.79 | 30.24 | 31.01 / 31.52 | FAIL −8.28 |
| COCO128 640 BGR-swap (对照) | calib_coco128_640_128_bgrswap | 128 | 47.11 | 29.57 | 31.46 / 34.91 | FAIL −8.96 |
| COCO128 512 | calib_coco128_512_128 | 128 | 51.43 | 31.78 | 21.65 / 23.17 | 低于 56.07；FP16 未测 |
| COCO128 480 | calib_coco128_480_128 | 128 | 48.15 | 30.36 | 18.94 / 20.64 | 低于 56.07；FP16 未测 |

- 校准集来源：`calib_coco128_*` 来自 Ultralytics `coco128-seg.zip`（COCO train2017 的 128 张，与评测用 val2017 300 张**不相交**）；`calib_nyu_640_128` 来自 NYU Depth V2 val 654 张中随机 128 张（seed 0），不在 COCO 评测集内。
- 预处理：先按 eval 同样的 letterbox 到目标尺寸（灰边 114），JPEG q95 保存，避免 toolkit 内部 resize 带来分布差异；所有校准图已预生成并记录 SHA（见 §6）。
- `COCO32`、`NYU128`、`BGR-swap` 与 `COCO128` 对比说明：校准域/数量最多带来 +0.83 AP50（COCO32），远不足以弥补 8.81 点缺口；颜色顺序对照（BGR-swap 47.11 vs 47.26）排除“校准图通道顺序错误”这一解释。
- 输出量化模拟（把 FP16 预测框按 INT8 输出步长 2.8 px、分数按 0.00385 量化，不重跑模型）：mask AP50 56.97（−0.10）、mask AP 36.71（−0.06）、bbox AP50 59.48（−0.58）、bbox AP 41.83（−1.12）。→ 掉点主要来自内部激活/权重量化，不是输出量化。
- 注：单次 latency 受共享板卡短时负载/温度影响，COCO32 的 p95 39.09 ms 偏高（p50 27.95）；默认 COCO128、NYU128、BGR-swap 的 p50/p95 都在 31–35 ms，关键 n-seg INT8 640 结果以多次一致的 ~31.4 ms 计。

## 5. Head 模式：one2one vs one2many（时间盒）

| 配置 | 输出契约 | mask AP50 | mask AP | mask AP75 | bbox AP50 | bbox AP | single p50/p95 (ms) | 结论 |
|---|---|---:|---:|---:|---:|---:|---|---|
| one2many FP16（基线） | detections [1,116,A] + proto；CPU NMS | 57.07 | 36.77 | 40.21 | 60.06 | 42.95 | 59.30 / 64.79 | 当前基线 |
| one2one FP16（raw/decoded, 图中跳过 topK） | boxes xyxy + sigmoid scores + coeffs + proto；CPU topK(300 class-anchor) 无 NMS | 57.67 | 36.95 | 38.97 | 60.48 | 43.55 | 59.77 / 59.99 | 可行；AP50 +0.60，AP75 −1.24；延迟几乎相同 |

- 导出关键：`YOLO.export` 会把 `model.end2end` 重置为 `args.nms is False`；不传 `nms=False` 时 one2one 分支会被静默换回 one2many（第一次导出就踩到，ONNX 节点全是 `cv2`）。传 `nms=False` 后：81 个 `one2one_*` 节点、0 个 `cv2` 节点；把 `head.postprocess` patch 成 transpose 以跳过 topK，得到 `output0 [1,116,8400]` = xyxy boxes + sigmoid scores + mask coeffs，`output1` = proto。
- 评测：`seg_matrix_eval_seg_one2one_board.py`，top 300 (anchor,class) 对、无 NMS，mask 解码同 one2many（coeff @ proto → bilinear → letterbox 反变换 → crop 到 xyxy 框）。AP 数字以此 CPU 后处理为准；未做 one2one INT8，也未做 L2/L3 更早截断（raw DFL/score）与 Ultralytics `tail.onnx`/ORT 对照。
- 模型：`yolo26n-seg-640-one2one-fp16.rknn`，SHA 见 §6；ONNX 保存在 `results/raw/ablation/seg_matrix/evidence/yolo26n-seg-640-one2one.onnx`。

## 6. 模型文件、SHA256 与校准清单

**权重（Ultralytics assets v8.4.0）**

| 文件 | SHA256 |
|---|---|
| yolo26n-seg.pt | `361fbfabab285c3237700b6bb91d7ecfa602cd945fffda8dbe1242829b71e73f` |
| yolo26s-seg.pt | `3da1d83e31caec96f9300eb4064f4f62882c133c7c264d63dfe61a7c197837a4` |
| yolo26m-seg.pt | `16b636f04e8fb6a325b3370f22dc5e5535ff473e384f4d041fd28d788f6ee9f5` |

**RKNN 模型**

| 模型 | 输入/精度 | SHA256 | host 路径 | 板端路径 |
|---|---|---|---|---|
| YOLO26n-seg 640 FP16 baseline | 640 / FP16 | `51be89fef0a11fa15573f381e7b52f3b6231e3f614f3daa768efdcd78cad9beb` | repo `models/yolo26n-seg-rk3588.rknn`（备份 `/home/yang/rknn232/weights/yolo26n-seg_rknn_model/`） | `/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn` |
| YOLO26n-seg 640 FP16 one2one | 640 / FP16 | `f786e4bc88e59431fc30c49017296aa010ae1af71510c9fd20334cb84c47a870` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-640-one2one-fp16.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-one2one-fp16.rknn` |
| YOLO26n-seg 640 INT8 COCO128 | 640 / INT8 | `701269ae45e871347f8ae29f29e2fe55825c0d4d84d04a5306ed2e082b392378` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn` |
| YOLO26n-seg 640 INT8 COCO32 | 640 / INT8 | `ce3e4c2e3767f98521b45fbc24dcbc94e66a49ae9c1fe969b265668dec6e10b2` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-640-coco32-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco32-int8.rknn` |
| YOLO26n-seg 640 INT8 NYU128 | 640 / INT8 | `cde95ba5338613bf530a6fff765dfd83f86ffe0d91b4dfe5ef3418d10bc42907` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-640-nyu128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-nyu128-int8.rknn` |
| YOLO26n-seg 640 INT8 BGR-swap | 640 / INT8 | `581c9828b78ba071575971785438727817ad7deaa9fbdb10984596fe4c4f68a3` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-640-coco128-bgrswap-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco128-bgrswap-int8.rknn` |
| YOLO26n-seg 512 INT8 | 512 / INT8 | `565154d2acb1ea58dd673ec8ec9d83ebc608d7c8ae41fd798fb3e68808f913b8` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-512-coco128-128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-512-coco128-128-int8.rknn` |
| YOLO26n-seg 480 INT8 | 480 / INT8 | `d6c9c68434b7d63e19b07f16dc123b3269e023bf618a15e3ea0be378aeefeeaf` | `/home/yang/rknn232/t19-seg/models/yolo26n-seg-480-coco128-128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-480-coco128-128-int8.rknn` |
| YOLO26s-seg 640 FP16 | 640 / FP16 | `b1c859065110000d053f4df86935b2109b84581f3316cad5d2aac7214de20bb7` | `/home/yang/rknn232/t19-seg/models/yolo26s-seg-640-coco128-128-fp16.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26s-seg-640-coco128-128-fp16.rknn` |
| YOLO26s-seg 640 INT8 | 640 / INT8 | `009d064bae799af77fbbb54b6216bef6f06c8ba2380ec6ba87f8f49adcfb8aeb` | `/home/yang/rknn232/t19-seg/models/yolo26s-seg-640-coco128-128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26s-seg-640-coco128-128-int8.rknn` |
| YOLO26m-seg 640 FP16 | 640 / FP16 | `ba42765f425ade47a737e547832f3384b81ea15908f64ea6a2a1ccf1db49ef05` | `/home/yang/rknn232/t19-seg/models/yolo26m-seg-640-coco128-128-fp16.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26m-seg-640-coco128-128-fp16.rknn` |
| YOLO26m-seg 640 INT8 | 640 / INT8 | `6b4f6f323468240e955b33519bd7e5f2b71d3ee986aded8567d2a37c8b5c26a4` | `/home/yang/rknn232/t19-seg/models/yolo26m-seg-640-coco128-128-int8.rknn` | `/home/cat/work/npu-bench/t19-seg/models/yolo26m-seg-640-coco128-128-int8.rknn` |

**校准集（vmware：`/home/yang/rknn232/t19-seg/calib/`；manifest 已复制到 `results/raw/ablation/seg_matrix/calib/`）**

| 校准集 | 来源 / 数量 / 预处理 | 图片数 | calib_list SHA256 |
|---|---|---:|---|
| calib_coco128_640_128 | COCO train2017 (Ultralytics coco128-seg.zip), 128 images, seed 0；letterbox 640, pad 114, JPEG q95 | 128 | `51402daf187bda19969376ca1fc24812fcff17f88943cedb8ffd3609c2651f85` |
| calib_coco128_640_32 | COCO train2017 (coco128-seg), 32 of 128, seed 0；letterbox 640, pad 114, JPEG q95 | 32 | `e398e5b52e8f7b8713c6d95dbe5c0e6603dcfb83f02880c033ed6ec706af10c0` |
| calib_nyu_640_128 | NYU Depth V2 official val images (654), random 128, seed 0；letterbox 640, pad 114, JPEG q95 | 128 | `7117b389b4fbdeea03067c3cb71fb1ac811ccc6f9f1d7cb1bed1d81f7d902bfb` |
| calib_coco128_640_128_bgrswap | channel-swapped copy of calib_coco128_640_128 (R/B swap)；letterbox 640, pad 114, JPEG q95 | 128 | `4a9ae175d3ade030fc713ad954d8bde29cde73a74bbb7d87fc15067c7462e061` |
| calib_coco128_512_128 | COCO train2017 (coco128-seg), 128, seed 0；letterbox 512, pad 114, JPEG q95 | 128 | `c8e289dcfeec55523da930581d5722a767bb344563bb582c337626092470f619` |
| calib_coco128_480_128 | COCO train2017 (coco128-seg), 128, seed 0；letterbox 480, pad 114, JPEG q95 | 128 | `25e648724af95ebec72b36875ac51b92b4931bba250a10d64a856aa051c2534f` |

**board 端模型/结果路径**：`/home/cat/work/npu-bench/t19-seg/{models,eval,scripts,logs}/`；评测预测 JSON 在 `/home/cat/work/npu-bench/t19-seg/eval/`（vmware 备份 `/home/yang/rknn232/t19-seg/preds/`）。

## 7. 可复现命令

```bash
# 0) 校准集（示例：COCO128@640）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/seg_matrix_make_calib.py \
  --src-dir /home/yang/rknn232/coco/coco128-seg/images/train2017 \
  --count 128 --seed 0 --imgsz 640 --out-dir /home/yang/rknn232/t19-seg/calib/calib_coco128_640_128

# 1) FP16 / 纯 PTQ INT8 导出（n/s/m；INT8 必须 --split-outputs）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/seg_matrix_export_rknn.py \
  --weights /home/yang/rknn232/weights/yolo26n-seg.pt --imgsz 640 --mode int8 --split-outputs \
  --calib-list /home/yang/rknn232/t19-seg/calib/calib_coco128_640_128/calib_list.txt \
  --out-dir /home/yang/rknn232/t19-seg/models --onnx-dir /home/yang/rknn232/t19-seg/onnx \
  --tag yolo26n-seg-640-coco128-128 \
  --manifest /home/yang/rknn232/t19-seg/manifests/yolo26n-seg-640-coco128-128.manifest.json
# FP16: --mode fp16 --tag ...（FP16 用 Ultralytics format=rknn quantize=16）
# 注意：并行导出同一个 .pt 会共用 weights/<name>.onnx；512/480 曾并发导致 512 误用 480 图，单独重建后才使用。

# 2) 板端 300 图评测（每 100 张拿一次 flock，可续跑）
bash /home/cat/work/npu-bench/t19-seg/scripts/seg_matrix_board_eval.sh \
  /home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn 640 \
  /home/cat/work/npu-bench/t19-seg/eval/n-seg-640-coco128-128-int8.json \
  /home/cat/work/npu-bench/val2017 /home/cat/work/npu-bench/subset/image_list.txt 100 300

# 3) COCOeval（vmware）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/seg_matrix_coco_eval.py \
  --gt /home/yang/rknn232/coco/subset/instances_val2017_subset300.json \
  --pred /home/yang/rknn232/t19-seg/preds/n-seg-640-coco128-128-int8.json \
  --out  /home/yang/rknn232/t19-seg/preds/n-seg-640-coco128-128-int8.metrics.json

# 4) 单 context 延迟（板端，共享 NPU 锁）
flock /tmp/t19_npu.lock -c '/home/cat/work/npu-bench/bench_rknn single \
  --model /home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn \
  --core auto --runs 120 --warmup 10 --json /home/cat/work/npu-bench/t19-seg/eval/single_n-seg-640-coco128-128-int8.json'

# 5) 标准 API RSS 增量
flock /tmp/t19_npu.lock -c 'python3 /home/cat/work/npu-bench/t19-seg/scripts/seg_matrix_rss.py \
  --model /home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn \
  --imgsz 640 --runs 50 --out /home/cat/work/npu-bench/t19-seg/eval/rss_...json'

# 6) one2one FP16（时间盒）
/home/yang/rknn232-venv/bin/python tools/npu/yolo26/seg_matrix_export_one2one.py \
  --weights /home/yang/rknn232/weights/yolo26n-seg.pt --imgsz 640 \
  --out-dir /home/yang/rknn232/t19-seg/models --tag yolo26n-seg-640-one2one \
  --manifest /home/yang/rknn232/t19-seg/manifests/yolo26n-seg-640-one2one.manifest.json
bash /home/cat/work/npu-bench/t19-seg/scripts/seg_matrix_board_eval_one2one.sh \
  /home/cat/work/npu-bench/t19-seg/models/yolo26n-seg-640-one2one-fp16.rknn 640 \
  /home/cat/work/npu-bench/t19-seg/eval/n-seg-640-one2one-fp16.json \
  /home/cat/work/npu-bench/val2017 /home/cat/work/npu-bench/subset/image_list.txt 100 300
```

## 8. 失败/踩坑记录（可复现）

- **全图 INT8 输出 scale 坍塌**：不拆输出时 `output0 [1,116,8400]` 的 int8 scale 由 boxes（0..640）主导，scores（0..1）全变 0（实测 max conf 0.0，模型在板上输出 0 检测）。拆成 4 输出后 scores 正常（scale 0.00385），但 AP 仍因内部量化掉 9.81 点。
- **512 并发导出竞态**：512 与 480 同时用 `yolo26n-seg.pt` 导出，`weights/yolo26n-seg.onnx` 被互相覆盖，512 的 RKNN 实际是 480 图（eval 直接报 outputs 尺寸不匹配）；删除后单独重建 512 才得到正确 SHA（§6）。480 未受影响；s/m 用不同权重文件名，无此竞态。
- **one2one 默认被重置**：`YOLO.export(format='onnx')` 默认 `nms` 不传，exporter 会执行 `model.end2end = self.args.nms is False` → False，one2one 被静默换回 one2many；必须 `nms=False`。
- **RKNN 2.3.2 输出布局**：INT8 split 模型的 proto 在 `RKNN_QUERY_OUTPUT_ATTR` 标准 attr 里是 `[1,32,160,160]` NCHW（与 bench native NHWC 不同），`rknn_ctypes` 的 want_float=1 标准 API 返回 NCHW，eval 按 NCHW reshape 正确；不要拿 native NHWC dims 套标准 API。
- **校准图顺序**：BGR-swap 对照（47.11 vs 47.26）排除色序问题；`quant_img_RGB2BGR` 默认 false 且 toolkit 以 RGB 读校准图。

## 9. 未做 / 阻塞 / 后续

- 500/1000/full COCO eval（本轮筛选固定 300 图）。
- 512/480 FP16 基线（无现成数据，未测）。
- s/m 512/480 变体。
- hybrid INT8（lead 明确本轮不需要）；但注意只保输出 FP16 的 hybrid 预计收益很小（输出量化模拟仅 −0.10 AP50），需要内部敏感层。
- QAT。
- YOLOv8n-seg / YOLO11n-seg 对照。
- one2one INT8 导出/评测；L2/L3 raw-head CPU decode（除 INT8 split-output 契约外）。
- PyTorch one2one val 未完成（CPU 上 mask AP 计算约 6.8 s/图，放弃）；one2one 结论来自板端 RKNN FP16 300 图评测。
- 机器人域有标注帧；本任务无机器人帧，仅用 NYU 室内图做校准域对照。
- s/m 的标准 API RSS 增量（只记录了 bench RSS）。

**本轮判定**：seg 纯 PTQ INT8 全规模精度不达标（n −9.81、s −12.65、m −16.63 AP50）；n FP16 640（one2many 57.07 或 one2one 57.67）是当前满足精度与 10 Hz 模型段预算的 seg 候选。若后续要 INT8 seg，应优先做内部敏感层 hybrid / L2-L3（CPU decode）/ QAT，而不是只把输出保 FP16。

**原始数据**：`tools/npu/yolo26/results/raw/ablation/seg_matrix/{summary.json,metrics/,latency/,rss/,manifests/,calib/,evidence/}`。
