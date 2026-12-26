# 票 19 seg 后处理 CPU 优化（seg-post-opt）

日期：2026-12-24。工作树：`.agents/worktrees/ticket-19-av-perception`（分支 `ticket-19-av-perception`，HEAD 4979075，未提交）。
落盘：`tools/npu/yolo26/results/raw/ablation/wp0/post_opt/`（`bench_summary.csv`、`bench_summary.json`、`final/` 原始 JSON/日志/正确性/线程确定性/样例 decode JSON）。
代码/工具：`tools/npu/yolo26/seg_decode.hpp`、`seg_decode.cpp`、`seg_decode_test.cpp`（修改）；`seg_post_opt_check.py`、`seg_post_opt_bench.sh`（新增）。**未改 app/src/robot_webrtc，未改既有板端 fixture/二进制。**

## 0. 结论摘要

1. **当前参考 C++ seg_decode 的 47.5 ms 里，61.8% 是 canvas→原图的全分辨率双线性+阈值（29.3 ms），15.7% 是 coeff×proto 点积（7.46 ms），8.0% 是 proto→canvas 双线性（3.82 ms），6.8% 是每帧 7.95 MB mask 分配/清零（3.23 ms），6.5% 是 80 类分数扫描（3.10 ms）。** 候选/NMS/letterbox 逆变换合计仅 ~0.1 ms。
2. **保持默认参考路径完全不变（plain 构建）：NYU p50/p95 47.52/47.60 ms，24 张 COCO+NYU 实测 mask 与 Python 参考 0 像素差（47,017,278 px vs C++ base、46,381,385 px vs Python matched），默认输出与 WP0 原二进制逐字段一致。** 当前共享板同会话复测 WP0 原二进制 47.37–47.47 ms（WP0 报告 44.1 ms 为当时板况；本报告所有对比均用同一轮 47.5 ms 基线）。
3. **同一二进制上的因子收益（NYU，单线程，A76 core4）**：mask 缓冲复用 47.5→45.7 ms；可分离双线性 47.5→34.7 ms（bit-exact）；SIMD（f16→f32 + NEON 点积）→41.2 ms（相对 fp16 构建 48.6）；**组合 V5（reuse+fast bilinear+SIMD）→24.29/24.38 ms**（相对 plain 1.96×，mask 0 像素差）。
4. **V5 + 4 线程绑 A76（core4–7）→ NYU 7.52/7.57 ms p50/p95；2 线程 11.88/11.92 ms。** COCO139（300 框）参考 14.61/14.67 → 3.29/3.34 ms；COCO1000（300 框、1.54M mask px）24.26 → 4.94/5.87 ms。**线程必须用持久池（每帧新建/join 4 线程会额外花 3–6 ms，曾使 4 线程比 2 线程还慢）；A55 完全不适合 post（单线程参考 202 ms、优化后 125 ms；4 线程 A55 仍 35.6 ms），生产必须绑 A76。**
5. **V3 模型空间（640 canvas）bbox-local mask**：NYU 单线程 5.77 ms、4 线程 A76 **2.89 ms p50 / 4.25 ms p95**；COCO139 4 线程 2.81/3.63 ms；mask 像素降到 1.40M/帧（NYU，5.67× 更少）。代价：阈值化后再重建到原图，vs 全分辨率参考像素差 0.094%、非加权 mean IoU **0.9965**、像素加权 IoU **0.99906**、min IoU 0.739（极小框 82 px 上差 24 px）；99.94% 框 IoU≥0.9。
6. **V2 proto 空间（160）bbox-local mask**：NYU 单线程 2.54 ms、4 线程 **1.88/1.91 ms**；COCO139 4 线程 2.17/2.20 ms；mask 像素仅 96.4k/帧（NYU，82× 更少）。但二值化在 160 网格造成明显精度损失：像素差 2.0%、非加权 mean IoU **0.912**、min 0.286，35% 框 IoU<0.9（小框/上采样图最差）。**不建议用于精细 mask 发布**；适合只做粗 mask/面积，或让票 20 接收 proto logits 再上采样阈值（本次未实现 logits 输出）。
7. **推荐**：
   - **若可接受 model-space mask（推荐给票 20）**：`mask_mode=Model, threads=4, worker_affinity=A76, simd=true, fast_bilinear=true, reuse_output=true`，优化构建加 `-march=armv8.2-a+fp16`。NYU 预计 seg post **p50 2.9 ms / p95 ~3–4.3 ms**（相比现在 44–48 ms 节省 ~40 ms），COCO139 2.8/3.6 ms；按 `mask_space/model` + `mask_rect` + 原图框发布 RLE。需注意极小框最坏 IoU 0.74。
   - **若必须与参考 mask 逐像素一致**：`mask_mode=Image` + 同样 V5/4 线程 A76，NYU **7.52/7.57 ms**（COCO139 3.29/3.34 ms，COCO1000 4.94/5.87 ms），0 像素差。
   - **V2 proto** 仅在允许粗 mask 或票 20 愿意在发布前上采样 proto logits 时考虑；直接把 160 二值 mask 上采样会掉精度。
   - **所有结果都必须用 A76（core4–7）**；A55 上 4 线程也不如 A76 单线程（NYU V5：A55 4 线程 35.6 ms vs A76 单线程 24.3 ms）。SIMD 需要 `-march=armv8.2-a+fp16`；不加该 flag 代码仍可编译运行（标量回退），fast bilinear/reuse/线程仍有效。
8. **未做/阻塞**：one2one head C++ 解码未实现（契约不同：xyxy+sigmoid 分数+topK 无 NMS；已有 Python 评测脚本和板端模型，NYU 原生输出已 dump 到 `post_opt/one2one_raw/`）；未接入 app/src；未在 2+2 NPU pool 并行负载下重测 CPU post 竞争；共享板无隔离（load average 0.45–0.80），多线程 p95 有抖动；未做 10 min/多轮中位数。

## 1. 环境与口径

| 项 | 值 |
|---|---|
| 板 | LubanCat-5 / RK3588 aarch64，Linux 6.1.172，g++ 13.3.0，8 核（core0–3 A55 max 1.8 GHz，core4–7 A76 max 2.352 GHz；测时 `scaling_cur_freq` 均为 max） |
| 模型 | `/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn`，8,280,994 B，SHA256 `51be89fef0a11fa15573f381e7b52f3b6231e3f614f3daa768efdcd78cad9beb` |
| 题面 | NYU 1536×864 → letterbox 640×360 pad_t=140（99 框/帧，mask 7,947,435 px/帧）；COCO139（640×426→640×426 pad_t=107，300 框/帧）；另有 COCO1000（640×480→640×480 pad_t=80，300 框/帧，1,543,150 mask px） |
| fixture | NYU 原生 FP16 det/proto 由本模型现跑 dump：`post_opt/nyu_raw/nyu_{det,proto}.f16`（99 dets；src 1536×864）；COCO 24 图沿用 WP0 `t19-bench/check/real/raw/`（未改） |
| 计时 | `seg_decode_test bench`：2 次 warmup + N 次 decode，steady_clock 单帧墙钟；p50/p95 为样本分位（n=40–100）；单线程用 `taskset -c 4`（A76）或 `-c 0`（A55）；多线程 worker 在池内 `sched_setaffinity` 绑核（a76=4–7，a55=0–3，all=4,5,6,7,0..） |
| 负载 | CPU-only 自测，不用 NPU，不加 `/tmp/t19_npu.lock`；共享板 load average 0.45–0.80，未观察到降频；本文所有数字为共享板同轮测量，不是隔离/多轮中位数 |
| 构建 | **参考 plain**：`g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN src/seg_decode_test.cpp src/seg_decode.cpp -Isrc -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/seg_decode_test_plain`；**优化构建** 同上加 `-march=armv8.2-a+fp16` 输出 `bin/seg_decode_test`（本次变体数字均用该二进制；plain 与 +fp16 二进制的标量参考路径差约 1 ms：47.52 vs 48.57，属编译选项效应，故默认参考基准用 plain 构建，优化路径用 +fp16 构建） |

说明：`bench_summary.csv/json` 汇总 58 次最终 benchmark；各变体 raw JSON 在 `post_opt/final/`。优化构建的默认标量路径（simd=false）48.57/48.66 ms，仅用于对照 `simd` 因子；跨因子比较时注意 baseline 基准。

## 2. 基线成本拆解（NYU，单线程 core4，`nyu_base_plain_profile_cpu4`）

总 47.49 ms（profile 总耗时；非 profile p50 47.52）：

| 阶段 | ms | 占比 | 说明 |
|---|---:|---:|---|
| scan | 3.103 | 6.5% | 80 类分数 max/argmax（672k 次 f16→f32）+ 4 box/32 coeff 有限性扫描 |
| cand | 0.026 | 0.05% | 候选筛选 + >30000 排序 |
| nms | 0.059 | 0.12% | class-aware NMS + keep 排序/max_det |
| transform | 0.010 | 0.02% | 每框 letterbox 逆变换/clip（double） |
| map | 0.283 | 0.6% | 每框 image→canvas→proto 坐标映射 |
| dot | **7.463** | **15.7%** | 99 框 ~86k proto 像素 × 32 coeff 点积（标量 f16→f32） |
| up1 | **3.815** | **8.0%** | proto→canvas 640 双线性 patch（原始 2D 4-load 形式） |
| alloc | **3.229** | **6.8%** | 每框 `mask.assign(bw*bh,0)`：每帧 7.95 MB 清零 + 99 次分配 |
| up2 | **29.323** | **61.8%** | canvas→原图 1536×864 双线性 + 阈值 + 写 7.95 MB mask |
| emit | 0.006 | 0.01% | push_back move（无拷贝） |

阶段和 47.32 ms 与 total 差 ~0.17 ms（计时分解/取整）。COCO1000 基线（25.60 ms profile）中 dot 10.27 ms（300 框）、nms 1.28 ms、up2 5.90 ms、up1 4.26 ms、scan 2.46 ms；即框数 300 时 dot/NMS 固定开销更突出。

## 3. 变体与因子收益

选项（默认全部关闭，保持参考行为；CLI：`seg_decode_test bench/decode ...`）：

| 名称 | SegPostOptions / CLI | 行为 |
|---|---|---|
| V1 ref | 默认 | 原始 image-space 全分辨率 mask；plain 与 +fp16 构建输出逐字段一致 |
| reuse | `reuse_output=true` / `--reuse-output 1` | decode 开始时回收调用方 out 的 mask 缓冲（pool，mutex 保护），`resize` 不重新清零/分配 |
| fast bilinear | `fast_bilinear=true` / `--fast-bilinear 1` | 两段双线性拆为可分离两遍（逐行水平再垂直）；每步运算顺序与参考相同，实测 bit-exact；复用 1 个 scratch 缓冲 |
| SIMD | `simd=true` / `--simd 1` | 需 +fp16 构建：det f16→f32 NEON；NHWC 32-coeff 点积 NEON（4-lane 分组求和，数值顺序变但 mask 实测 0 差异） |
| V5 image all | 上述三项 | 全分辨率、精确 mask、最快精确路径 |
| V3 model | `mask_mode=Model` / `--mask-mode model` | 只做 proto 点积 + proto→canvas（640）双线性 patch，在 canvas 网格阈值输出 mask；`mask_space="model"`，`mask_rect` 为 640 canvas 像素坐标（含参考 resize support），框/类别/分数仍为原图坐标 |
| V2 proto | `mask_mode=Proto` / `--mask-mode proto` | 只做 160 proto 网格点积+阈值；`mask_space="proto"`，`mask_rect` 为 proto 坐标，无 up1/up2 |
| V4 threads | `threads=2/4`, `worker_affinity=A55/A76/All` | 持久 worker pool 在 detections 间动态分发（atomic index），每线程独立 Scratch；输出顺序不变，t1/t4 dets 逐字节相同（sha256 见 `thread_determinism.json`） |
| threshold | `conf_thres=0.25` / `--conf 0.25` | 候选筛选阈值实验；不是默认推荐 |
| profile | `profile=true` / `--profile 1` | 输出阶段 ms 到 stats（仅单线程时逐阶段；多线程为 worker 求和，不用于墙钟） |

### 3.1 NYU 因子拆解（单线程 core4，p50/p95 ms）

| 变体 | 构建/选项 | p50 | p95 | 相对 plain base |
|---|---|---:|---:|---:|
| V1 base | plain，默认 | 47.517 | 47.600 | 1.00× |
| V1 base（优化构建标量） | +fp16，默认 | 48.571 | 48.662 | 0.98×（编译 flag 副作用） |
| reuse | +fp16, reuse | 45.659 | 45.730 | 1.04× |
| fast bilinear | +fp16, fast | 34.699 | 34.852 | 1.37× |
| SIMD | +fp16, simd | 41.153 | 41.226 | 1.15×（相对 fp16 base 1.18×） |
| **V5 image all** | +fp16, reuse+fast+simd | **24.286** | **24.379** | **1.96×** |
| V3 model | +fp16, model+reuse+fast+simd | 5.765 | 6.905 | 8.24× |
| V2 proto | +fp16, proto+reuse+fast+simd | 2.542 | 2.562 | 18.7× |

V5 profile（24.09 ms）：scan 2.245、dot 1.221、up1 1.129、alloc 0.811、up2 **18.187**、map 0.277、nms 0.055、cand 0.029、transform 0.008、emit 0.007。SIMD 把 scan 3.10→2.25、dot 7.46→1.22；可分离 up1 3.82→1.13、up2 29.32→18.19；reuse 把 alloc 3.23→0.81（剩余为回收/取缓冲/post 开销）。单线程剩余瓶颈仍是 up2（18.2 ms，75%），因此多线程是最大收益。

V3 model profile（6.75 ms profile）：scan 2.183、dot 0.940、up1 1.131、up2(阈值)1.897、alloc 0.138、map 0.278、nms 0.050。V2 proto profile（2.59 ms profile）：scan 1.511、dot 0.820、up2(阈值)0.111、alloc 0.013、map 0.007、nms 0.049。

### 3.2 多线程与 A55/A76 绑核（NYU，ms）

| 变体 | 1t A76 | 2t A76 | 4t A76 | 4t All | 1t A55 | 4t A55 |
|---|---:|---:|---:|---:|---:|---:|
| V1 base plain | 47.52/47.60 | — | — | — | 202.19/202.47 | — |
| V5 image all | 24.29/24.38 | 11.88/11.92 | **7.52/7.57** | 7.53/7.57 | 124.93/125.39 | 35.57/35.86 |
| V3 model | 5.77/6.91 | 3.77/4.78 | **2.89/4.25** | — | 29.28/29.41 | 7.50/8.47 |
| V2 proto | 2.54/2.56 | 2.10/2.73 | **1.88/1.91** | — | 13.15/13.31 | 3.10/3.69 |

- V5 4t 比 1t 快 3.2×（2t 2.04×）；V3/V2 在 4t 下受线程池唤醒/任务数限制，加速 2.0×/1.35×，但绝对延迟已很低。All 与 A76 相同（4 线程按 4,5,6,7 优先分配）。
- **A76/A55 差异巨大**：单线程 V1 4.26×，V5 5.14×，V3 5.08×，V2 5.17×；4 线程仍差 4.7×（V5）/2.6×（V3）。必须显式绑 A76。
- 线程创建开销：未用池时每帧 4 std::thread 创建/join 额外 3–6 ms（NYU V5 t4 13.4 ms、V2 t4 5.9 ms，比 t2 还慢）；改为持久池后消除（warmup 首次建线程，不计入稳态；生产需先 warmup 一次）。

### 3.3 COCO139 / COCO1000（300 框）

| 场景/变体 | p50 | p95 | 来源 |
|---|---:|---:|---|
| COCO139 V1 plain 单线程 | 14.605 | 14.665 | `coco139_base_plain_cpu4` |
| COCO139 V1 +fp16 标量 | 15.239 | 15.286 | `coco139_base_fp16_cpu4` |
| COCO139 V5 image 单线程 | 7.471 | 7.542 | `coco139_all_cpu4` |
| COCO139 V5 image 2t A76 | 4.294 | 5.194 | `coco139_all_t2_a76` |
| COCO139 V5 image **4t A76** | **3.294** | **3.343** | `coco139_all_t4_a76` |
| COCO139 V5 image 4t A55 | 10.481 | 10.561 | `coco139_all_t4_a55` |
| COCO139 V3 model 单/4t A76 | 4.985 / **2.814** | 5.913 / 3.634 | `coco139_model_*` |
| COCO139 V2 proto 单/4t A76 | 2.688 / **2.165** | 2.713 / 2.188 | `coco139_proto_*` |
| COCO1000 V1 plain 单线程 | 24.260 | 24.342 | `coco_base_plain_cpu4` |
| COCO1000 V5 image 单线程 | 12.101 | 12.169 | `coco_all_cpu4` |
| COCO1000 V5 image 4t A76 | **4.943** | **5.868** | `coco_all_t4_a76` |
| COCO1000 V3 model 单/4t A76 | 9.117 / 4.989 | 9.212 / 5.146 | `coco_model_*` |
| COCO1000 V2 proto 单/4t A76 | 4.136 / 3.199 | 4.183 / 3.805 | `coco_proto_*` |

COCO139 复现 WP0 的 ~15 ms 基线；COCO1000 框面积更大（1.54M vs ~0.86M mask px），基线 24 ms。300 框小 mask 场景下固定成本占比高（scan 2.16、NMS 1.27、线程调度等），所以 V3 相对 V5 收益小（4.99 vs 4.94），V2 则有收益（3.20 ms）；但 COCO 这类 300 框小 mask 不是当前机器人域主要场景。

### 3.4 阈值 conf=0.25（候选筛选）

- 25 个真实 fixture 合计存活框从 4848 降到 **162**（NYU 99→**0**；COCO1000 300→16），成本降到 scan-only 下界：NYU V5 image 单线程 1.51/1.83 ms（0 框），4 线程 1.77/1.82 ms，model/proto 4t ~1.50 ms；COCO1000 V5 image 单线程 2.92/2.94 ms（16 框，vs 12.10），4 线程 1.98/2.00 ms；COCO1000 model/proto 4t 1.82/1.62 ms。
- 结论：conf 0.25 可去掉 ~97% 计算，但召回损失巨大（NYU 全灭），**不能作为默认语义**；只说明固定成本（scan+convert ~1.5–2.1 ms）是当前 99 框以外的地板。若生产改用 conf 门限需重新做精度评估；本次只测成本与存活数，不做 AP 结论。

### 3.5 one2one head（未做，阻塞说明）

- 板端 `t19-seg/models/yolo26n-seg-640-one2one-fp16.rknn` 已用 same NYU 输入跑通并 dump：`post_opt/one2one_raw/nyu_{det,proto}.f16`；输出形状仍 det[116,8400]+proto[160,160,32]。
- 但 one2one 契约与 one2many 不同：boxes 为 **xyxy**、scores 为 **sigmoid**、后处理为 **class-anchor topK 无 NMS**（见 `seg_matrix_eval_seg_one2one_board.py`）。直接用本 C++（cxcywh+max class+NMS）解码不安全，且未实现 C++ one2one（topK + xyxy + 无 NMS）解码与正确性对照，因此**本次未做 one2one 成本对比**。按已有 seg_matrix 数据，one2one 模型单次 rknn_run 约 59.8 ms（与 one2many 59.3 同量级）；mask 解码成本对框数/面积敏感，若实现 C++ one2one，预计掩码成本结构与 V3/V5 相同，框数由 conf/topK 决定，需另开小任务验证。

## 4. 正确性

### 4.1 默认参考与合成 fixture

- `seg_decode_check.py synthetic` 在 plain 与 +fp16 二进制均通过：f16 NHWC 与 f32 NCHW 各 297/297 框匹配，max score 差 5e-10，box 差 0，mask 443,543 px 差 0，IoU min 1.0（`final/synthetic_compare_final*.json`）。
- NYU + 24 COCO 真实 fixture 共 25 张：C++ base 与 WP0 原二进制逐字段一致（前次核对 `run/nyu_orig.json`，dets 99/99 所有字段相等）；与 Python 参考 `matched 4798 / py 4845 / cpp 4848`、`unmatched_py 47 / unmatched_cpp 50`，均为既有 **NMS 分数并列时 numpy quicksort 非稳定排序**差异（WP0 24 图 42/45，加 NYU 5/5），非本次回归；匹配框 max box 差 1.42e-14、max score 差 5e-10。
- 所有变体的检测集合/框/分数与 C++ base **完全一致**（25 图指数级核对 `vs_base_det_equal=true`，box/score 差 0；threads t1 vs t4 在 NYU+COCO139 的 image/model/proto 6 组 dets JSON sha256 全部相同，见 `final/thread_determinism.json`）。
- Image-space 变体（fast_image、simd_image、v5_image）：与 Python 参考匹配的 4798 框 / 46,381,385 px 差 **0**；与 C++ base 全部 4848 框 / 47,017,278 px 差 **0**；fast 可分离双线性 bit-exact，SIMD 点积虽有求和顺序差但在全部真实 fixture 上无阈值翻转。

### 4.2 低分辨率 mask 变体（vs base 全 4848 框，含 Python tie 未匹配框；image-space 重建）

| 变体 | 空间 | mask 像素/帧 NYU | 与 base 像素差/比 | 非加权 mean/min IoU | 像素加权 IoU | 说明 |
|---|---|---:|---:|---:|---:|---|
| V3 model | 640 canvas | 1,401,391（图像 7,947,435 的 17.6%） | 44,129 / 0.094% | **0.9965 / 0.7391** | **0.99906** | 99.94% 框 IoU≥0.9；最差为 82 px 极小 mask 差 24 px；大框≥10k px mean≥0.9989 |
| V2 proto | 160 proto | 96,416（1.21%） | 939,596 / 2.00% | 0.9099 / 0.2857 | 0.9800 | 35.3% 框 IoU<0.9；小框/上采样 COCO 图最差；大框≥100k px mean 0.986 |

（对 Python 匹配子集 4798 框：V3 image diff 43,245 / 46,381,385 = 0.093%，mean 0.9965 / min 0.739；V2 diff 923,616 = 1.991%，mean 0.9121 / min 0.2857。V3 的 model 网格下采样参考 IoU mean 0.966 / min 0.690（diff 4.9%），说明在低分辨率网格上与参考二值 mask 本就有重采样差异，而重建回原图后的最终 mask 达 0.999 像素加权 IoU。NYU 单图：V3 image mean 0.983 / min 0.953 / diff 0.36%；V2 mean 0.936 / min 0.809 / diff 1.50%。）

结论：V3 model-space 的最终 mask 与参考高度一致（>99.9% 像素相同），适合作为压缩 mask 方案；V2 proto-space 二值 mask 对小目标/边界损失明显，不建议直接用于需要轮廓质量的发布。阈值 conf=0.25 的 161 个存活匹配框 mask 仍精确（image）/低分辨率（proto diff 1.49%），但框集不完整，仅作阈值因子参考。

## 5. 推荐与给票 20 的接入说明

1. **推荐配置（生产默认候选）**：
   ```cpp
   yolo26::SegPostOptions opt;
   opt.nc = 80; opt.n_coeff = 32;
   opt.mask_mode = yolo26::MaskMode::Model;   // 若要精确 mask 改 MaskMode::Image
   opt.threads = 4;
   opt.worker_affinity = yolo26::AffinityMode::A76; // core4-7；绝不要放 A55
   opt.simd = true;
   opt.fast_bilinear = true;
   opt.reuse_output = true;                   // 调用方需复用同一 out vector，不长期持有旧 mask
   ```
   构建加 `-march=armv8.2-a+fp16`；首帧前 warmup 一次以建好线程池；默认不设置这些选项时行为与 WP0 参考一致（plain 构建 47.5 ms）。
2. **输出语义**：`SegDetection.mask_space` 标出 `image/model/proto`；`mask_rect`（mask_x0/y0/w/h）单位为对应空间。Model 坐标是 640 input canvas 像素（letterbox 后），映射回原图：`x_img=(x_canvas - pad_l)*img_w/new_w`，`y_img=(y_canvas - pad_t)*img_h/new_h`；mask 重采样用与 C++ 相同的半像素双线性坐标。Proto 坐标是 160 proto 网格，先按 `x_canvas = pad_l + (p+0.5)*input_w/proto_w - 0.5` 映射到 canvas 再映射原图。样例 JSON 见 `final/decode_nyu_v3_model.json`、`decode_nyu_v2_proto.json`、`decode_nyu_base.json`。票 20 可按 `mask_space` 用 RLE/bitpack 发布；NYU 上 model 空间 mask 像素为 image 的 1/5.67，proto 为 1/82。
3. **收益预期**：NYU 1536×864 大框场景 seg post 从 ~44–48 ms 降到 **~2.9 ms p50（model）/ 7.5 ms p50（image exact）**；即使按 p95 ~4.3/7.6 ms 计，也比原 44.5 ms p95 节省 ~37–40 ms，足以让单 seg context run+post 从 ~102 ms 降到 ~65–70 ms（不再必然拖垮 10 Hz；具体仍取决于 NPU run 与系统其它固定开销）。COCO139 3.3 ms（image exact）/2.8 ms（model）。
4. **若票 20 对极小目标 mask 要求 min IoU>0.9**：可在 cpp 侧做混合策略（大框用 model、小框 <~1000 px 走 image 精确路径）或改为输出 model/proto logits 由发布端上采样后阈值；这两项本次未实现，属于后续小改。

### 5.1 与 NPU pool 的集成实测（2026-12-24 23:44–23:45，板端 `bench_rknn_opt`）

把优化解码器接进 WP0 的 `pool` 模式（`--dup 0`、每 worker 独立 context、window 4、10 Hz、10 s、1536×864 输入、`--post both`，
seg 参数 `--seg-mask-mode model --seg-threads 4 --seg-affinity a76 --seg-simd 1 --seg-fast-bilinear 1 --seg-reuse 1`）：

| 配置 | 轮次 | e2e p50 / p95 | seg post p50 / p95 | depth post p50 / p95 | seg run p50 / p95 | depth run p50 / p95 | 丢帧 |
|---|---|---:|---:|---:|---:|---:|---:|
| 2+2 AUTO | 1 | **59.65 / 64.02 ms** | **2.88 / 2.99 ms** | 4.54 / 4.57 ms | 56.32 / 60.45 ms | 36.38 / 40.20 ms | 0 |
| 2+2 AUTO | 2 | 63.23 / 105.26 ms | 2.89 / 8.62 ms | 4.52 / 20.03 ms | 59.80 / 95.97 ms | 39.34 / 70.29 ms | 0 |
| 1+1 分核（seg core2 / depth core0） | 1 | 60.16 / 77.57 ms | 2.87 / 2.97 ms | 4.55 / 4.57 ms | 56.85 / 61.30 ms | 36.11 / 39.85 ms | 0 |
| 1+1 分核 | 2 | 63.95 / 68.64 ms | 2.87 / 2.90 ms | 4.53 / 4.55 ms | 60.65 / 61.39 ms | 39.70 / 39.84 ms | 0 |
| **2+2 AUTO（整进程 taskset A76，2026-12-25 复测）** | 1 | **62.33 / 64.00 ms** | 2.88 / 3.05 ms | 4.51 / 4.53 ms | 59.08 / 60.74 ms | 39.91 / 40.21 ms | 0 |
| **1+1 分核（整进程 taskset A76）** | 1 | **64.39 / 64.88 ms** | 2.87 / 2.89 ms | 4.51 / 4.53 ms | 61.19 / 61.58 ms | 39.63 / 39.94 ms | 0 |

- 与 WP0 基线（2+2 AUTO、post both、参考解码器）**e2e p95 105.5 ms** 相比，优化后干净轮次 **64.0 ms**（−41.5 ms），
  seg post 从 44.1/44.5 ms 降到 **2.88/2.99 ms**；RSS 增量 ~140 MiB（2+2）/ ~76 MiB（1+1），NPU max 41–42 °C。
- `seg_mask_pixels_total` 从基线 794,743,500 降到 140,139,100（17.6%），与 §4.2 的 model-space mask 像素占比一致，说明 Model mask 路径确实生效。
- 轮次 2 的 2+2 出现全模型同时变慢的瞬时尾部（seg/depth run p95 同时升到 96/70 ms）。后续在 stage smoke 上定位：**worker 线程落 A55 会让 depth run p50
  从 39 ms 升到 ~69 ms、seg run 从 60 升到 ~100 ms**（`perception_stage_smoke.md` §6）；bench 的模型 worker 线程未绑核，因此这类尾部最可能来自内核把 worker
  调度到 A55。2026-12-25 用 `taskset -c 4-7`（A76）复测两个配置：2+2 e2e p95 **64.0 ms**、1+1 **64.9 ms**，p50 62.3/64.4 ms（上表末两行）。
- 1+1 分核单 seg context 的 run+post 从 ~102–103 ms 降到 **~60 ms**，10 Hz 不再必然排队；未绑核时 p99 曾到 88–92 ms，A76 绑核后 p99 67.8 ms（单轮 100 帧）。

## 6. 失败/限制/未做清单

- **one2one C++ 解码未做**（契约不同，见 §3.5）；模型/原生输出 fixture 已备好。
- **未做隔离/多轮中位数**：共享板 load 0.45–0.80；多线程 p95 有调度抖动（如 NYU V3 t4 p95 4.25 ms vs p50 2.89；COCO139 t4 all p95 3.34 vs p50 3.29）。数字用于方案对比，最终验收需隔离板复测。
- **已在 bench `pool` 中做 2+2 / 1+1 并发验证（§5.1）**，但**未在完整生产 app（含采集/EIS/3D/跟踪/发布）中验证**；多 seg context 同时 post 时 4 线程池会互相超订 CPU，生产建议 2 个 context 各 2 线程或集中队列，需要票 20 联调复测。
- **A55 结果仅供参考**：A55 上任务耗时 4–5×，4 线程 A55 仍慢，生产必须绑 A76；若系统其他线程占用 A76，需重新测 affinity/线程数（2t A76 11.9 ms 仍远低于基线）。
- **conf 0.25 不是精度结论**：只验证了存活框数/成本，NYU 0 框说明会丢召回。
- **+fp16 flag 对默认标量路径 +1 ms 副作用**：默认参考验证请用 plain 构建；优化生产构建用 +fp16 且 simd=true。
- **未改 app/src**（按要求），未改既有 board fixtures/二进制；board 临时目录 `post_opt/` 仅新增文件（~6 MB 结果 + 若干 raw fixture），未清理既有数据。

## 7. 复现命令

板端 `cd /home/cat/work/npu-bench/t19-bench/post_opt`：

```bash
# 构建（plain 参考 / +fp16 优化；源码在 src/，来自工作树 tools/npu/yolo26）
g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN src/seg_decode_test.cpp src/seg_decode.cpp \
  -Isrc -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib \
  -lrknnrt -o bin/seg_decode_test_plain
g++ -O3 -std=c++17 -pthread -march=armv8.2-a+fp16 -DSEG_DECODE_TEST_WITH_RKNN \
  src/seg_decode_test.cpp src/seg_decode.cpp -Isrc -I/home/cat/.local/include \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/seg_decode_test

# NYU bench（单线程 core4；多线程去掉 --cpu 4 加 --threads 4 --worker-affinity a76）
taskset -c 4 bin/seg_decode_test bench \
  --det-file nyu_raw/nyu_det.f16 --proto-file nyu_raw/nyu_proto.f16 \
  --src-w 1536 --src-h 864 --new-w 640 --new-h 360 --pad-l 0 --pad-t 140 \
  --iters 100 --reuse-output 1 --fast-bilinear 1 --simd 1 --mask-mode model --out final/x.json

# 全部最终 benchmark（见 final/run.log 与 bench_summary.csv）
bash src/seg_post_opt_bench.sh

# 正确性（Python 参考 + C++ base 全覆盖；25 fixture ~54 s）
python3 src/seg_post_opt_check.py --cpp bin/seg_decode_test \
  --ref-module-dir /home/cat/work/npu-bench/t19-bench \
  --nyu-dir nyu_raw --coco-dir ../check/real/raw \
  --work check_all_final --variants base,fast_image,simd_image,v5_image,v3_model,v2_proto,conf025_image,conf025_proto \
  --out final/correctness_all.json

# 合成正确性（plain 与 +fp16 均跑）
python3 ../seg_decode_check.py synthetic --cpp bin/seg_decode_test --work check_synth_final
```

板端工作目录：`/home/cat/work/npu-bench/t19-bench/post_opt/`（`src/`、`bin/`、`nyu_raw/`、`one2one_raw/`、`final/`、`check_all_final/`、`check_synth_final*/`）。工作树原始结果：`tools/npu/yolo26/results/raw/ablation/wp0/post_opt/`（`bench_summary.csv/json` 与 `final/`）。

pool+post 集成复现（板端 `/home/cat/work/npu-bench/t19-bench`，源码从工作树 `tools/npu/yolo26/{bench_rknn,seg_decode}.cpp` 复制到该目录后编译）：

```bash
g++ -O3 -std=c++17 -pthread -march=armv8.2-a+fp16 bench_rknn.cpp seg_decode.cpp -I. \
  -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt \
  -o bin/bench_rknn_opt
flock /tmp/t19_npu.lock -c "./bin/bench_rknn_opt pool \
  --seg-model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn \
  --depth-model /home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
  --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 \
  --window 4 --dup 0 --post both --seg-mask-mode model --seg-threads 4 --seg-affinity a76 \
  --seg-simd 1 --seg-fast-bilinear 1 --seg-reuse 1 \
  --seg-input-file /home/cat/work/npu-bench/seg_in_640.rgb \
  --depth-input-file /home/cat/work/npu-bench/t19-bench/inputs/depth_in_640x480.rgb \
  --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 \
  --json post_opt/pool_post_opt/2p2_auto_both.json"
```

结果归档：`tools/npu/yolo26/results/raw/ablation/wp0/post_opt/pool_post_opt/`（`2p2_auto_both{,_r2}.json`、`1p1_split_both{,_r2}.json`）。
