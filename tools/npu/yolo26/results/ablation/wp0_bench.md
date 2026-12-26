# WP0 测量底座、C++ seg 后处理参考与 pool+post 基线（票 19）

日期：2026-12-24。工作树：.agents/worktrees/ticket-19-av-perception（分支 ticket-19-av-perception）。
原始 JSON：tools/npu/yolo26/results/raw/ablation/wp0/（另有 diag/ 存 dup-context 证据）。执行脚本也一并落盘（run_*.sh、*.log）。
所有板端命令均在 flock /tmp/t19_npu.lock 下执行；RK3588 为与其他子任务共享的板，测量期间有并行任务、NPU 约 47–56 °C。**本文数字是当前共享板上的 WP0 基线，不是隔离/三轮中位数后的最终选型数字。**

## 0. 结论摘要

1. **C++ seg 解码与 Python 参考一致**：合成 fixture（f16 NHWC + f32 NCHW）297/297 框完全一致、mask 0 像素差；24 张真实板端原生输出 4704/4746 框匹配，匹配框的最大框差 1.4e-14、最大分数差 5e-10、38,509,640 个 mask 像素 0 差异。仅 42/45 个框因 **NMS 分数并列时 numpy quicksort 的非稳定排序**与 C++ 确定性 tie-break 不同而未匹配（细节见 §3）。
2. **当前候选组合（lead 2026-12-24 指定）n-seg FP16 640 + n-depth INT8 640×480 rect**，2+2 AUTO、window 4、10 Hz、post both：**model_max p95 105.4 ms，e2e p95 105.5 ms，0 丢帧**；seg post p50/p95 44.1/44.5 ms；depth post p50/p95 4.6/20.6 ms；RSS 增量 134.2 MiB。模型段（post none）p95 为 75.0 ms，seg 后处理把它推到 105 ms。
3. **1+1 分核 / 1+2 在 10 Hz 下不可用（当前 seg 参考后处理）**：单 seg context 的 run + seg post ≈ 102–103 ms > 100 ms，10 Hz 提交会排队。1+1 分核（seg core0 / depth core1）post both 的 e2e p95 **388.9 ms**；1+2 AUTO post both p95 **291.6 ms**。同样输入 1+1 分核 post none 仅 89.0 ms。**瓶颈是 seg 后处理，不是 depth。**
4. **参考 seg 后处理成本远高于票面 3–5 ms 预留**：1536×864 NYU 帧（99 框/帧，大框，7.95M mask 像素/帧）单 context p50/p95 **44.37/44.42 ms**；640×426 COCO 帧（300 框/帧，小框，0.86M mask 像素/帧）p50/p95 **15.0/37.9 ms**。成本主要由总 mask 面积决定。WP4 必须优化后处理（阈值/top-k/one2one、mask 分辨率、线程/绑核、输出 RLE 范围等）。
5. **rknn_dup_context + zero-copy native 输出有正确性坑**：dup context 的 native seg 输出未被写入（2 个 seg context 时只有 base context 的帧有检测；标准 API 下 base/dup 输出完全一致）。**所有带 post 的 pool 运行均用 --dup 0**；bench_rknn 在 --dup 1 --post 时会 stderr 警告并写 dup_post_warning:true。复现见 §10.1。
6. **CORE_0_1_2（所有 context 都用 mask 7）在多 context pool 下表现极差**：2+2 core7 10 s 丢 25/100 帧、e2e p95 549 ms；3+3 core7 丢 26/100、p95 615 ms。单模型 single --core 7 正常（seg 59.5/60.5 ms、depth 131.9/163.0 ms）。多 context 请继续用 AUTO 或按模型分核，不要给每个 context 都设 7。
7. **batch 1/2/3（单模型 seg）**：16.82 / 31.45 / 41.14 fps（N 个 context、每波 N 帧；RKNN 2.3.2 无 batch 维 API）。RSS 53.3/81.1/108.6 MiB。附录性质。
8. **n-depth INT8 候选**：768 2+2 post both 的 model_max p95 129.5 ms；736×416 p95 125.6 ms；640×480 p95 105.4 ms。depth 换快后，2026-12-24 这批数据里 **seg（FP16 + 参考 post）成为临界路径**。

## 1. 环境与模型

| 项 | 值 |
|---|---|
| 板端 | LubanCat-5, RK3588 aarch64, Linux 6.1.172, g++ 13.3.0, librknnrt **2.3.2** (api 429f97ae6b, drv 0.9.8), NPU 频率全程 1,000,000,000 Hz |
| 转换环境 | x86 /home/yang/rknn232-venv（rknn-toolkit2 2.3.2、ultralytics 8.4.250、torch 2.4.0+cpu、opencv 4.11.0.86） |
| 输入 | 1536×864 源（seg_in_640.rgb / depth_in_768.rgb 等既有原始文件；COCO139 场景另生成了 640 及 768 输入）；seg 640 letterbox 灰边 114（new 640×360, pad_t 140）；depth stretch |
| depth 后处理 | 输出米制深度；native NHWC；FP16→FP32 或 INT8 反量化 → 如指定则 bilinear align_corners=True resize 到 1536×864；valid = finite 且 0.001<v<100 |
| 校准 | FP16 无校准；depth INT8 均用 32 张 NYU train 图（nyu_train32，sha256 38de4c4d3e4b8f69b0d5730115b18436105286515531e4da27932becf6fe8fd3）；seg INT8 coco128（本次未用于 WP0 延迟对比） |

| 角色 | 模型文件 | 字节 | SHA256 |
|---|---|---:|---|
| seg FP16 | models/yolo26n-seg-rk3588.rknn | 8,280,994 | 51be89fef0a11fa15573f381e7b52f3b6231e3f614f3daa768efdcd78cad9beb |
| depth FP16 | models/yolo26n-depth-rk3588.rknn | 12,621,496 | 90c686eba968795e7e53ccc53806f3d2e7e3df71c6abee79c04a7d7599ef4352 |
| depth INT8 768 | t19-depth/models/n_depth_768_stretch_int8_c32_nyu.rknn | 7,029,138 | a532bcf47be97afc3542f9b9ee42f4989df62db18c8cb28b4497a5835a82200f |
| depth INT8 736×416 | t19-depth/models/n_depth_736x416_stretch_int8_c32_nyu.rknn | 6,882,194 | f90870050a5b658ce20e382f82f4eb505061b92609b39975833ee5ca01239b3f |
| depth INT8 640×480 | t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn | 6,883,794 | 5b12e541edcdbf2431a8cac53bf4a9a407601b5739c310434e78e380eb4751ca |
| seg INT8（未进 WP0） | t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn | 5,290,413 | 701269ae45e871347f8ae29f29e2fe55825c0d4d84d04a5306ed2e082b392378 |

说明：seg INT8 当前精度 47.26（lead 2026-12-24），不进候选；且该 RKNN 输出是 split head（boxes[1,4,8400]、scores[1,80,8400]、coeffs[1,32,8400]、output1），与 WP0 seg_decode 要求的两输出契约不同，未测。

## 2. 测量口径

- **single**：warmup 后零拷贝 rknn_run 计时（zero_copy_run_ms）；同时保留标准 API（rknn_inputs_set + rknn_outputs_get(want_float=1)）对照（std_api_ms）。
- **pool**：提交时间戳 → 两个模型都完成（含排队、输入 memcpy、rknn_run）。--post seg|depth|both 时在 worker 内执行 CPU 后处理，完成信号在 post 之后发出，因此 e2e / frame 时间含 post。
- **model_max / pair_max**：pair_max_ms = pct(max(提交→seg完成, 提交→depth完成))，按帧统计，含队列等待；与 e2e 基本一致（join 线程只多 <0.1 ms）。**报告里的 model_max p95 就是 pair_max_ms.p95。**
- **seg_run_ms / depth_run_ms**：纯 rknn_run；seg_frame_ms / depth_frame_ms：提交→该模型 run+post 完成；seg_post_ms / depth_post_ms：worker 内 CPU 后处理。
- **seg post 参数**：conf 0.001（严格 >，class-aware max），class-aware NMS IoU 0.7，max_det 300，mask 阈值 0.0，letterbox 逆变换，mask 为原图分辨率下裁剪到框内的布尔图（非 RLE）；实现已做 **bbox-local**（只计算框覆盖的 proto 区域），不是 Python 那样整图 640×640 再 resize。与 eval_seg_board.py 语义一致，见 §3。
- **depth post**：INT8 输出按 RKNN_QUERY_OUTPUT_ATTR 的 qnt 参数反量化（AFFINE_ASYMMETRIC：(q - zp) * scale）；bench JSON 记录 depth_output 的 type/qnt_type/zp/scale。
- **p99 口径**：本次 pool 运行 10–15 s（约 75–150 帧），p99 只是 75–150 帧样本的粗估，不能当长跑 p99；长跑 p99 留到系统验收。
- **输入/场景**：除特别注明外，pool 的 seg 输入为 NYU 1536×864 源（seg_in_640.rgb，99 框/帧，mask 面积大），depth 输入为 depth_in_768.rgb / 对应 resize；COCO139 用 val2017/000000000139.jpg 的 640 letterbox 和 768 stretch 输入（300 框/帧，小框）。
- **post 与 dup**：全部带 post 的 pool 用 --dup 0（原因见 §10.1）；pool none 比较了 dup=0/1。

## 3. 正确性 gate

### 3.1 实现与参考

- 参考：tools/npu/yolo26/eval_seg_board.py（postprocess，conf 0.001、class-aware NMS IoU 0.7、max_det 300、proto×coeff、cv2 bilinear、letterbox 逆变换、mask>0、按框裁剪）。
- C++：seg_decode.hpp / seg_decode.cpp（C++17，无第三方依赖）。读取 detections [rows, anchors]（rows = 4 box xywh + nc 分数 + 32 coeff，channel-major，等价 [1,116,8400]）与 prototypes（native NHWC [1,H,W,32]，也支持标准 API 的 NCHW）。float32 计算候选/NMS/分数；逐框 inverse letterbox 用 double；proto logits 与两段 bilinear 用 float32（与 cv2 的 half-pixel 映射一致）。输出框（原图坐标 double）、cls（0..79）、score、框内 mask（本地矩形 + 0/1）。
- 测试工具：seg_decode_test.cpp（run：板端真实图片跑 RKNN 原生输出并 dump fixture + C++ 解码 JSON；decode：离线 fixture 解码；bench：纯解码计时）；seg_decode_check.py（synthetic / real 对比，调用 eval_seg_board.postprocess 作为参考）。

构建（板端）：

~~~bash
g++ -O3 -std=c++17 -pthread bench_rknn.cpp seg_decode.cpp \
  -I. -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/bench_rknn
g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN seg_decode_test.cpp seg_decode.cpp \
  -I. -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/seg_decode_test
~~~

### 3.2 合成 fixture

合成 8400 锚点、80 类、32 coeff、随机 prototype（seed 1234），覆盖：400 个不重叠 class-0 框（NMS 后 413 个 → max_det 截断到 300）、重叠同/异类框、重复框抑制、全零 coeff（空 mask 丢弃）、NaN/inf box/coeff、界外/过小框；letterbox 1536×864 → 640×360 pad_t=140。

| 路径 | Python dets | C++ dets | matched | max score 差 | max box 差 | mask 像素差 | mask 像素比较 | mask IoU min |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| det F16 + proto NHWC F16 | 297 | 297 | 297 | 5.0e-10 | 0.0 | 0 | 443,543 | 1.0 |
| det F32 + proto NCHW F32 | 297 | 297 | 297 | 5.0e-10 | 0.0 | 0 | 443,543 | 1.0 |

合成结果：synthetic_compare.json（含 f16/f32 两套）。结论：阈值、NMS、max_det、letterbox、mask 计算在合成 fixture 上与 Python 参考完全一致。

### 3.3 真实板端输出（24 张 COCO val2017 图）

流程：Python 准备 24 张 640 letterbox raw RGB → C++ seg_decode_test run 用 zero-copy native NHWC 输出跑 RKNN（dump *_det.f16、*_proto.f16）并解码 → 同一 fixture 用 Python 原生参考解码；另跑 eval_seg_board.py 标准 API 结果作第二参考。

| 对比 | Python dets | C++ dets | matched | unmatched py/cpp | max score 差 | max box 差 | mask 像素差 | 像素比较 | mask IoU min |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| C++ native vs Python native（同 fixture） | 4746 | 4749 | 4704 | 42 / 45 | 5.0e-10 | 1.42e-14 | 0 | 38,509,640 | 1.0 |
| C++ native vs Python 标准 API（eval_seg_board） | 4746 | 4749 | 4704 | 42 / 45 | 5.0e-10 | 1.42e-14 | 0 | 38,509,640 | 1.0 |

- **未匹配框原因**：全是 NMS 分数并列的顺序差异，不是解码差异。例：图 7281 有 class 17 的两个 anchor 8252/8272，分数同为 0.7783203125、框重叠约 0.98；numpy argsort(-score)（quicksort，不稳定）先选 8272，C++ 稳定按 anchor 升序先选 8252。匹配到的框全部 box/score/mask 一致。用 stable tie-break 复算，24 张图相对 numpy 的 kept anchor 对称差为 91（升序）/139（降序）；C++ 采用升序，已是最接近 numpy 的简单规则之一。**如果要严格逐框一致，需要把参考 NMS 改成稳定排序（或接受并列时的等价框）。**
- **API 一致性**：C++ native 对 Python standard 的结果与 C++ native 对 Python native 完全相同（未匹配数、box/score/mask 差都一样），说明 native NHWC 与标准 API 输出在这批图上等价；输出行序/布局 [1,116,8400]（4+80+32）和 proto NHWC [1,160,160,32] 均经核验。
- 原始：native_compare.json、std_compare.json、real_compare_summary.json、real.log；合成：synthetic_compare.json、meta.json。24 张为 WP0 gate，未做 300 图 C++ 精度评测（精度 AP 仍由 Python eval 路径负责）。

### 3.4 depth INT8 反量化验证

- n_depth_768_stretch_int8_c32_nyu：output0 INT8 NHWC [1,768,768,1]，qnt_type=2（AFFINE_ASYMMETRIC），zp=-128，scale=0.0588703416；20+3 次 decode 的 valid 数 = 30,523,392 = 23×1,327,104（resize 到 1536×864 后的全部像素），说明反量化公式与 rknn_outputs_get(want_float=1) 数值范围一致。
- n_depth_736x416_stretch_int8_c32_nyu：output [1,416,736,1]，zp=-128，scale=0.0589089543；valid 同样全像素。
- n_depth_640x480_stretch_int8_c32_nyu：output [1,480,640,1]，zp=-128，scale=0.0749190301；valid 全像素。
- 注：native NHWC 输出 attr 的 qnt 字段与 RKNN_QUERY_OUTPUT_ATTR 一致（bench_rknn v3+ 同时查两者，使用 standard attr 的 qnt 参数，native attr 的布局/类型决定读取格式）。

## 4. bench_rknn 扩展（schema bench_rknn/2）

新增/变更（保持旧 CLI 兼容）：

- --post none|seg|depth|both（single/pool）；--src-w/--src-h（seg letterbox 逆变换源尺寸）；--depth-post-w/--depth-post-h（depth 输出 resize 目标，0 表示只反量化）；--seg-input-file / --depth-input-file（真实输入 raw RGB，尺寸须等于模型输入）；--monitor-hz（pool 1 Hz 采样）。
- core mask：token auto、all、0/1/2（单核 1/2/4，旧语义）、3..7（组合掩码）、0_1_2/CORE_0_1_2→7；--seg-cores 7,7 --depth-cores 7,7 可用；--seg-cores 0,1 --depth-cores 2,0 仍是按 context 的旧语义。
- batch 模式：--model M --batch 1|2|3 [--cores ...] [--seconds 5] [--input-file raw.rgb]。实现是 **N 个 context、每波 N 帧**（RKNN 2.3.2 无 batch 维 API），JSON 注明 batch_kind=context_parallel_wave；不是真实 batch tensor。
- JSON 新增：schema / schema_version:2、模型路径+字节+SHA256、post/post_seg/post_depth/dup_post_warning、pair_max_ms、seg_frame_ms/depth_frame_ms、seg_post_ms/depth_post_ms（depth 再分 convert_ms/resize_ms）、post_meta（检测数/mask 像素/valid 数/post_errors）、depth_output（type/qnt/zp/scale）、monitor.samples[]（1 Hz: rss/hwm/temp_npu/temp_max/npu_freq/submitted/completed）。
- --dup 1 --post 会 stderr 警告（见 §10.1）；--dup 1 的纯 run 计时仍可用。
- single --post 也会在 post_meta 累计 warmup+timed 的总检测数/mask 像素，便于确认 post 真的跑了。
- 修复了非方模型 native NHWC 输入 H/W 顺序（[1,H,W,C]）；736×416 / 640×480 的 depth pool 用 v4 重跑（v4 构建已包含全部上述字段）。

## 5. 当前候选组合：n-seg FP16 640 + n-depth INT8 640×480 rect

模型表见 §1（640×480 模型：input native NHWC [1,480,640,3]，output [1,480,640,1] INT8，单 context 零拷贝 p50/p95 **39.35/39.64 ms**，来自 depth 矩阵 agent 的 single_n_depth_640x480_stretch_int8_c32_nyu_core0.json；single post 验证见 §7.2）。

### 5.1 pool+post（10 s，10 fps，window 4，auto 输入 NYU 1536×864）

| 文件 | 布局（seg+depth） | 核（seg/depth） | post | 提交/完成/丢弃 | e2e p50/p95/p99 | model_max p95 | seg_frame p95 | depth_frame p95 | seg_run p95 | depth_run p95 | seg_post p50/p95 | depth_post p50/p95 | RSS after MiB（增量） | temp NPU max °C |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cand_640x480_2p2_auto_post.json | 2+2 | AUTO/AUTO | both | 100/100/0 | 102.7/105.5/130.2 | **105.4** | 105.4 | 90.8 | 61.2 | 71.0 | 44.1/44.5 | 4.6/20.6 | 153.1 (134.2) | 52.7 |
| cand_640x480_1p1_split_post.json | 1+1 | [1]/[2]（seg core0 / depth core1） | both | 100/100/0 | 270.7/388.9/399.7 | 388.7 | 388.7 | 62.0 | 60.3 | 47.9 | 44.0/44.2 | 4.5/6.7 | 90.0 (71.1) | 50.8 |
| cand_640x480_1p2_auto_post.json | 1+2 | AUTO/AUTO,AUTO | both | 100/100/0 | 213.2/291.6/310.4 | 291.4 | 291.4 | 90.8 | 60.8 | 69.4 | 43.9/44.3 | 4.5/20.1 | 110.9 (92.0) | 49.9 |
| cand_640x480_2p2_auto_nopost.json | 2+2 | AUTO/AUTO | none | 100/100/0 | 70.9/75.0/75.3 | 75.0 | 64.0 | 74.9 | 63.8 | 74.7 | 0 | 0 | 123.3 (104.3) | 48.1 |
| cand_640x480_1p1_split_nopost.json | 1+1 | [1]/[2] | none | 100/100/0 | 56.5/89.0/97.1 | 88.7 | 88.7 | 43.8 | 88.4 | 43.7 | 0 | 0 | 75.1 (56.1) | 47.2 |

### 5.2 解读

- **2+2 AUTO post both**：模型段（post none）p95 75.0 ms，加 seg/depth post 后 model_max p95 105.4 ms、e2e 105.5 ms；seg 后处理 p50 44.1 ms 直接把 seg_frame 推到 105 ms（seg_run p95 61.2 ms + post ≈ 102 ms），depth_frame p95 90.8 ms 已不是临界路径。0 丢帧；RSS 增量 134.2 MiB；NPU 52.7 °C。**这是目前最快的候选组合，但模型段 75 ms 已高于 60–65 ms 设计目标，加 post 后 105 ms；system p95 还会叠加固定开销，100 ms 硬门槛仍未达到，需要继续优化 seg post + NPU 调度/模型。**
- **1+1 分核**：单 seg context 的 run+post 约 102–103 ms > 100 ms 周期，10 fps 下排队。尽管 depth 只要 ~40–48 ms、0 丢帧，e2e p95 仍到 **388.9 ms**。post none 时同一布局 p95 89.0 ms（说明排队完全是 post 造成）。**1+1 分核在当前 seg 参考后处理下不能满足 10 Hz；只有把 seg post 降到 ~10–20 ms 才可能重新考虑。**
- **1+2**：同样受单 seg context 限制，e2e p95 291.6 ms；多出的 depth context 救不了 seg 排队。
- post none 的 1+1 p95 89.0 ms 比 2+2 的 75.0 ms 差，原因未完全隔离（单核绑核 + 共享板噪声）；作为探索值，不作结论。
- 该组所有 pool 运行 dup=0；depth_output 为 INT8 AFFINE zp=-128 scale=0.0749190301；valid_total = 100×1,327,104（resize 到 1536×864 后全部像素）。

## 6. 其他 depth INT8 候选（n-seg FP16 不变）

模型表见 §1。均为 2+2/1+2 AUTO、dup=0、post both、10 s、10 fps、window 4。

| 文件 | depth 模型 | 布局 | 提交/完成/丢弃 | e2e p50/p95/p99 | model_max p95 | seg_frame p95 | depth_frame p95 | seg_run p95 | depth_run p95 | seg_post p50/p95 | depth_post p50/p95 | RSS after MiB（增量） | temp NPU max °C |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cand_2p2_sfp16_d768i8.json | 768 INT8 | 2+2 | 100/100/0 | 103.9/129.6/134.9 | 129.5 | 129.5 | 115.8 | 64.8 | 109.5 | 44.1/64.3 | 4.7/4.8 | 172.7 (153.4) | 53.6 |
| cand_1p2_sfp16_d768i8.json | 768 INT8 | 1+2 | 99/99/1 | 307.0/398.7/404.3 | 398.6 | 398.6 | 115.0 | 61.3 | 110.0 | 44.1/44.2 | 4.7/4.8 | 130.4 (111.1) | 51.8 |
| cand_2p2_sfp16_d736i8.json | 736×416 INT8 | 2+2 | 100/100/0 | 104.5/125.9/144.3 | 125.6 | 125.6 | 92.1 | 63.5 | 70.7 | 44.0/63.7 | 4.6/21.0 | 153.0 (134.1) | 55.5 |
| cand_1p2_sfp16_d736i8.json | 736×416 INT8 | 1+2 | 100/100/0 | 280.3/390.2/400.9 | 390.0 | 390.0 | 45.5 | 61.0 | 40.9 | 44.0/44.0 | 4.5/4.6 | 110.8 (91.9) | 51.8 |

- 768 INT8 2+2 的 depth_run p95 109.5 ms，虽然单 context 70.8/73.9 ms，但 2+2 与 seg 竞争后变慢；seg post p95 64.3 ms，seg 成为临界路径（model_max 129.5）。1+2 因单 seg context 排队到 398.7 ms 并丢 1 帧。
- 736×416 INT8 2+2：depth_run p95 70.7 ms，model_max 125.6 ms；seg 仍是瓶颈。1+2 同样因单 seg context 到 390 ms（但 0 丢帧）。
- 640×480 的 2+2（§5）比 768/736 更低（105.4 vs 129.5/125.6 ms p95），主要赢在 depth 更快且 640×480 在 2+2 下 depth 不再成为临界路径；seg 的 post 成本不变。
- single post 验证（core0，20 runs）：
  - cand_single_d768i8_post.json：run p50/p95 70.81/73.90 ms，post p50/p95 4.69/4.76 ms，run+post p95 78.59 ms，std p50 72.94 ms，RSS 48.6 MiB。
  - cand_single_d736i8_post.json：run 40.48/40.71 ms，post 4.55/4.58 ms，run+post p95 45.26 ms，std p50 39.79 ms，RSS 38.8 MiB。

## 7. FP16 基线、COCO 场景与 single

### 7.1 FP16 n-depth 768 基线（seg FP16 + depth FP16 768，dup 对比）

| 文件 | 布局 | dup | post | 提交/完成/丢弃 | e2e p50/p95/p99 | model_max p95 | seg_frame p95 | depth_frame p95 | seg_run p95 | depth_run p95 | seg_post p50/p95 | depth_post p50/p95 | RSS after MiB（增量） | temp NPU max °C |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| pool_post_2p2_auto_dup0_r1.json | 2+2 | 0 | both | 150/150/0 | 145.6/176.8/222.0 | 176.7 | 137.7 | 176.7 | 70.9 | 167.5 | 44.2/66.0 | 5.9/6.1 | 224.2 (199.6) | 53.6 |
| pool_post_2p2_auto_dup0_r2.json | 2+2 | 0 | both | 150/150/0 | 145.7/175.1/188.7 | 175.0 | 136.2 | 175.0 | 70.1 | 165.1 | 44.2/66.0 | 6.0/6.2 | 224.2 (199.6) | 54.5 |
| pool_none_2p2_auto_dup0_r1.json | 2+2 | 0 | none | 120/120/0 | 138.5/167.2/173.8 | 167.1 | 106.6 | 167.1 | 106.2 | 166.6 | 0 | 0 | 192.2 (167.6) | 52.7 |
| pool_none_2p2_auto_dup0_r2.json | 2+2 | 0 | none | 120/120/0 | 138.4/170.7/174.0 | 170.6 | 105.6 | 170.6 | 105.1 | 170.1 | 0 | 0 | 192.2 (167.6) | 51.8 |
| pool_none_2p2_auto_dup1_r1.json | 2+2 | 1 | none | 120/120/0 | 136.8/161.3/175.1 | 161.0 | 106.8 | 161.0 | 106.3 | 160.8 | 0 | 0 | 176.0 (151.4) | 50.8 |
| pool_post_coco139_2p2_auto_dup0.json | 2+2 | 0 | both | 100/100/0 | 145.4/179.8/186.2 | 179.7 | 109.7 | 179.7 | 70.2 | 166.8 | 15.0/37.9 | 6.0/7.6 | 210.0 (185.4) | 51.8 |
| single_seg_post_core0.json | 1 seg | - | seg | 30 timed (35 decodes) | - | - | - | - | run 60.99/62.21 | - | 44.37/44.42 | - | 71.3 | - |
| single_depth_post_core0.json | 1 depth | - | depth | 20 timed (23 decodes) | - | - | - | - | run 133.02/133.92 | - | - | 5.87/5.94 | 81.7 | - |

- 当前共享板 FP16 2+2 none p95 167–171 ms（dup0）或 161 ms（dup1），比票 01 历史隔离基线 144.0 ms 慢约 17–27 ms；**本文不把跨温度/跨负载数字直接与历史 144 混排**，只看同轮对比。post both 相对 none 增加约 5–9 ms（depth 仍是临界路径，seg post 大部分与 depth run 重叠）。
- COCO139 场景（300 框/帧、小框）：seg_post p50/p95 仅 15.0/37.9 ms（对比 NYU 99 框大框 44.2/66.0 ms），但 depth FP16 仍把 model_max 推到 179.7 ms。**post 成本由 mask 面积主导，不是单纯框数。**
- 基线 RSS 峰值增量：2+2 FP16 post 199.6 MiB（after 224.2，before 24.6）；none dup0 167.6；none dup1 151.4；COCO 185.4。均 ≤256 MiB 增量口径，但 2+2 FP16 post 已到 200 MiB，加上系统其他模块余量不大。

### 7.2 single / CORE_0_1_2 小对比

| 文件 | 模型 | core/mask | post | run p50/p95 | post p50/p95 | run+post p95 | std API p50 | RSS MiB |
|---|---|---:|---|---:|---:|---:|---:|---:|
| single_seg_core7.json | n-seg FP16 | 7（CORE_0_1_2） | none | 59.48/60.45 | - | - | 74.81 | 62.8 |
| single_depth_core7.json | n-depth FP16 | 7 | none | 131.85/163.03 | - | - | 149.81 | 73.0 |
| single_seg_post_core0.json | n-seg FP16 | 1（core0） | seg | 60.99/62.21 | 44.37/44.42 | 106.58 | 75.83 | 71.3 |
| single_depth_post_core0.json | n-depth FP16 | 1 | depth | 133.02/133.92 | 5.87/5.94 | 139.78 | 149.94 | 81.7 |

- 单模型 core7（CORE_0_1_2）与单核相近（seg p95 60.5 vs 62.2；depth p95 163 vs 134，p95 受共享板噪声影响，探索值），单模型用 7 没有明显收益也没有明显退化。
- **但多 context 全部用 7 会严重退化**：见 §8。
- single seg 的 post_meta.seg_dets_total=3465 = 35×99（warmup 5 + timed 30），post 确实每次都跑了；single depth valid_total=30,523,392 = 23×1,327,104。

## 8. 调度对比（探索，FP16 depth 768，post none，10 s）

| 文件 | 布局 | 核 | 提交/完成/丢弃 | e2e p50/p95/p99 | model_max p95 | seg_frame p95 | depth_frame p95 | seg_run p95 | depth_run p95 | RSS after MiB | temp NPU max °C |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| pool_none_2p2_auto_dup0_r1.json | 2+2 | AUTO/AUTO | 120/120/0 | 138.5/167.2/173.8 | 167.1 | 106.6 | 167.1 | 106.2 | 166.6 | 192.2 | 52.7 |
| pool_none_2p2_auto_dup1_r1.json | 2+2 | AUTO/AUTO | 120/120/0 | 136.8/161.3/175.1 | 161.0 | 106.8 | 161.0 | 106.3 | 160.8 | 176.0 | 50.8 |
| pool_none_2p2_core7_dup0.json | 2+2 | 7,7 / 7,7 | **75/75/25** | 482.7/549.4/582.9 | 549.2 | 536.3 | 549.2 | 298.0 | 314.8 | 192.1 | 49.0 |
| pool_none_3p3_auto_dup0.json | 3+3 | AUTO×3 / AUTO×3 | 100/100/0 | 139.7/164.3/209.5 | 164.1 | 101.0 | 164.1 | 100.6 | 163.7 | 270.6（~246 delta） | 48.1 |
| pool_none_3p3_core7_dup0.json | 3+3 | 7,7,7 / 7,7,7 | **74/74/26** | 468.4/615.3/684.0 | 615.2 | 615.2 | 512.6 | 477.7 | 424.0 | 270.7（~246 delta） | 48.1 |

- **3+3 AUTO** 在当前共享板上 p95 164.3 ms，与 2+2 dup0 167–171 ms 同级（3+3 历史 179.7 vs 2+2 144 的结论不再直接可比）；但 RSS after 270.6 MiB（增量约 246 MiB，接近 256 门槛），3+3 仅作吞吐探索。
- **所有 context 都设 CORE_0_1_2=7 会让 NPU 运行时间暴涨（seg_run 298→477 ms），10 fps 丢 25–26% 帧，p95 550–615 ms。** 结论：多 context pool 不要把每个 context 都绑到三核；用 AUTO 或按模型分核（seg/depth 不同核集合）。
- 2+2 dup1 比 dup0 快约 6–9 ms（共享权重/内部内存布局差异或噪声，需在隔离环境复测）；dup1 的 native 输出问题见 §10.1，带 post 时不能用。

### 8.1 batch 1/2/3（seg FP16 单模型，5 s，AUTO）

| 文件 | batch | fps | per-frame ms | wave p50/p95 ms | run p50/p95 ms | RSS after MiB | temp NPU end °C |
|---|---:|---:|---:|---:|---:|---:|---:|
| batch_seg_b1.json | 1 | 16.82 | 59.45 | 59.49/59.95 | 59.39/59.85 | 53.3 | 47.2 |
| batch_seg_b2.json | 2 | 31.45 | 31.80 | 63.95/64.64 | 63.62/64.34 | 81.1 | 47.2 |
| batch_seg_b3.json | 3 | 41.14 | 24.31 | 71.06/86.25 | 70.25/73.21 | 108.6 | 48.1 |

说明：batch N = N 个 context、每波 N 帧完成后的吞吐；不是 batch tensor。吞吐近似线性到 3 context（16.8→41.1 fps），但 3 context 的 run p95 升到 73 ms；仅作 30Hz/吞吐附录。

## 9. 内存、温度与 1 Hz 记录

- 每个 pool JSON 的 monitor.samples[] 为 1 Hz 采样（t_s, rss_kb, hwm_kb, temp_npu_c, temp_max_c, npu_freq_hz, submitted, completed），另有启动/结束温度、峰值温度、RSS/HWM。
- 代表性 15 s 2+2 FP16 post r1（pool_post_2p2_auto_dup0_r1.json）：RSS t=0 195.2 MiB → t=1 s 228.8 MiB，此后到 15 s 保持 228.8 MiB 不变（HWM=228.8 MiB）；说明在 15 s 内无继续增长。注意这是 15 s 短测，不是 10 min 稳定结论。
- 温度：NPU 起始 48–54 °C，运行峰值 49–56 °C（不同轮次/共享板负载），全程 NPU 频率 1 GHz，未观察到降频。
- 内存增量（rss_after - rss_before，before 约 19–25 MiB 的基础进程）：FP16 2+2 post 199.6 MiB；640×480 2+2 post 134.2 MiB；768 2+2 post 153.4 MiB；736×416 2+2 post 134.1 MiB；640×480 1+1 post 71.1 MiB；FP16 2+2 none dup1 151.4 MiB；3+3 AUTO none 约 246 MiB。**均 ≤256 MiB 增量口径，但 3+3 与 FP16 2+2 post 已接近门槛。**
- 1+1 分核 640×480 post 的 RSS 仅 90.0 MiB（增量 71.1），是内存最省的布局，但延迟不达标；如果 seg post 优化后能降到 ~20 ms，1+1 分核值得重测。

## 10. 关键发现、风险与阻塞

### 10.1 rknn_dup_context + zero-copy native 输出（阻塞正确 post）

- 复现（diag/）：
  - pool_1ctx_dup1.json：1 个 seg context，30 帧 → seg_dets_total=2970 = 30×99（正常）。
  - pool_2ctx_dup1.json：2 个 seg context（dup=1），30 帧 → seg_dets_total=1485 = **15×99**（只有一半帧有检测）；pool_2ctx_dup0.json（dup=0）→ 2970 = 30×99。
  - 2+2 smoke（dup=1，20 帧）也是 990 = 10×99。
  - Python ctypes 标准 API 测试 diag/dup_test.log：base 和 dup 两个 context 顺序运行，输出完全一致（scores_max 0.2283935546875, n>0.001 387, det_mean 6.758874893188477, proto_mean 0.3839437961578369）。**说明 dup context 本身能正确计算；问题在 dup context 的 native NHWC I/O mem 绑定（RKNN 2.3.2），并不是模型或 post 代码。**
- 影响：现有 2+2/3+3 baseline 用 dup=1 只测了 rknn_run 延迟，延迟数字仍可参考；但任何从 dup context 的 rknn_tensor_mem 读 seg native 输出（做 post/评测）的路径会拿到空结果。**WP0 所有 post 运行改用 --dup 0。** 生产若要用 dup=1 省内存，需改用标准 API（或验证“所有 dup 完成后再统一 bind I/O mem / 重新 bind”的修复），否则会出现一半帧空检测。
- 我们未测“先 dup、再统一 bind I/O mem”的顺序；这是下一步最值得做的 root-cause/绕行验证。
- depth INT8 在 2s dup=1 smoke 中 valid 计数正常，但未单独隔离；仍需验证 dup 对 depth 单输出的影响。

### 10.2 seg 参考后处理的成本

- 现有 C++ 参考已做 bbox-local 双线性（不是 Python 整图 resize）；1536×864 场景 99 框、7.95M mask 像素/帧 → p50 44 ms（单 context），并发 2+2 时 p95 66 ms；COCO 300 框、0.86M 像素/帧 → p50 15 ms、p95 38 ms。
- 票面预留 3–5 ms **明显不够**；需要 WP4 的 post 优化（选定 top-K/one2one 无 NMS、限制低分大框的 mask 面积、mask 降分辨率或延迟到跟踪后只算少部分目标、A76 绑核/多线程、避免每帧分配、与 NPU 更好的重叠）。在优化前，任何“模型段 p95 ≤70 ms + 固定开销 33–38 ms”的 100 ms 预算都还要额外挤出 ~30 ms。
- 目前 640×480 组合的 2+2 post both p95 105.4 ms，其中 seg run ~61 ms + seg post ~44 ms；模型段 post none p95 75.0 ms。**seg 是当前临界路径，不是 depth。**
- 1+1/1+2 的单 seg context 在当前 post 下 10 Hz 排队严重（p95 291–389 ms），不要作为低延迟布局。

### 10.3 seg INT8 与 split head

- lead 告知 n-seg 纯 PTQ INT8 精度 47.26，不进候选。
- 现有 t19-seg/models/yolo26n-seg-640-coco128-128-int8.rknn 是 4 输出 split head（boxes/scores/coeffs/proto），seg_decode 当前只接收完整 [1,116,8400] + proto。bench 的 detect_seg_outputs 已显式拒绝 split head（不再误识别），--post seg 会报错退出。将来若要支持 split head，需要先确认 scores 是否已 sigmoid、再实现 concat/反量化；不要在未验证契约前进入 post 计时。

### 10.4 其他局限

- 共享板（其他子任务同时跑 NPU/CPU）；温度 47–56 °C；部分轮次 p95 受调度/热影响明显（例如 2+2 core7 与单 depth core7 的 p95）。
- p99 样本量 75–150 帧，不能当长跑 p99；10 min 稳定性、SOF→发布 system p95 仍需 Phase 4 系统验证（EIS/RGA/MPP/ByteTrack 等未在本 WP0 计入）。本报告的 pool+post 不含采集/RGA/EIS/ByteTrack/发布。
- 未做 A55/A76 绑核的 seg post 对比、未做多线程 post、未做 tail.onnx/ORT 对比；这些是 WP4/E4 的因子。
- 输入场景单一（NYU 1536×864 + COCO139）；seg post 成本对 mask 面积敏感，最终选型应在机器人域帧上复测。
- depth 640×480/736×416 的 rect 逆变换在最终系统中需按 depth 矩阵定义的预处理严格实现；本 WP0 的 depth post 统一 resize 到 1536×864 仅用于 post 成本口径（valid 计数已核对）。

## 11. 文件与复现命令

- 代码：tools/npu/yolo26/bench_rknn.cpp（扩展）、seg_decode.hpp、seg_decode.cpp、seg_decode_test.cpp、seg_decode_check.py。
- 语义/正确性：results/raw/ablation/wp0/ 下 synthetic_compare.json、native_compare.json、std_compare.json、real_compare_summary.json、real.log、cpp_f16.json、cpp_f32.json、meta.json；diag/ 下 dup 证据。
- 基准 JSON：results/raw/ablation/wp0/ 下 pool_*.json、single_*.json、cand_*.json、batch_seg_b*.json。
- 执行脚本/日志：同目录 run_wp0.sh、run_cand.sh、run_736.sh、run_cand640.sh、run.log、cand*.log、rerun736.log。脚本里的绝对路径是板端 /home/cat/work/npu-bench/...。

复现命令（板端 /home/cat/work/npu-bench/t19-bench，均用 flock；完整参数见脚本）：

~~~bash
# 构建
g++ -O3 -std=c++17 -pthread bench_rknn.cpp seg_decode.cpp -I. -I/home/cat/.local/include \
  -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/bench_rknn
g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN seg_decode_test.cpp seg_decode.cpp \
  -I. -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o bin/seg_decode_test

# 正确性（合成；真实 24 图）
python3 seg_decode_check.py synthetic --cpp ./bin/seg_decode_test --work check/synth
flock /tmp/t19_npu.lock -c "python3 seg_decode_check.py real --cpp ./bin/seg_decode_test \
  --model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn \
  --images /home/cat/work/npu-bench/val2017 --list /home/cat/work/npu-bench/subset/image_list.txt \
  --limit 24 --work check/real"

# 当前候选 combo：n-seg FP16 + n-depth INT8 640×480，2+2 AUTO post both
flock /tmp/t19_npu.lock -c "./bin/bench_rknn pool \
  --seg-model /home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn \
  --depth-model /home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn \
  --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto \
  --fps 10 --seconds 10 --window 4 --dup 0 --post both \
  --seg-input-file /home/cat/work/npu-bench/seg_in_640.rgb \
  --depth-input-file /home/cat/work/npu-bench/t19-bench/inputs/depth_in_640x480.rgb \
  --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 \
  --json wp0/cand_640x480_2p2_auto_post.json"
~~~

1+1 分核、1+2、FP16 基线、CORE_0_1_2、3+3、batch 的完整命令见同目录 run_wp0.sh / run_cand640.sh。

### 附：core token 对照

--seg-cores 0 = core0（mask 1）；1 = core1（mask 2）；2 = core2（mask 4）；3..7 = 组合掩码；7 / 0_1_2 / CORE_0_1_2 = 三核全开。1+1 分核命令使用 --seg-cores 0 --depth-cores 1（即 core0 / core1）。
