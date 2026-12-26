# WP5 GPU 环境/数据/权重 readiness + 剪枝/蒸馏 smoke（2026-12-24）

范围：票 19 §5 剪枝+蒸馏候选轨的 GPU 服务器准备与最小可行 smoke。**仅 readiness 与可反传验证，不包含精度/板端延迟评测**。所有数字来自原始 JSON（`../raw/ablation/wp5_gpu_readiness/`），未测项明确标出。

## 1. 环境与权重（lab `lj@10.99.16.13` / ai3090）

| 项 | 值 |
|---|---|
| GPU / driver | 4× RTX 3090 24GB；driver 580.196.07（driver CUDA 13.0） |
| 共享状态（探测时） | 4 卡均被他人占用，util 100%，空闲显存 4.4–8.1GB；选 3 号卡（8.1GB 空闲）跑 2-iter smoke，峰值分配 1.28GB |
| CPU / RAM / 磁盘 | 64 核 / 125GB；`/hd_2t` 余 192GB，`/` 余 109GB |
| venv | `/hd_2t/lj/t19/venv`（python 3.10.12，独立创建，未改他人 env） |
| 版本 | torch 2.4.0+cu121、torchvision 0.19.0+cu121、ultralytics 8.4.250、torch-pruning 1.6.1（import version 1.6.0）、numpy 2.2.6、opencv-python 5.1.0.95、pyyaml/matplotlib/pandas |
| 安装源 | `mirrors.cloud.tencent.com/pypi/simple`；lab 上 pypi.org/tuna 不可达，aliyun/tencent/download.pytorch.org/github 可达 |
| x86 转换机 | `/home/yang/rknn232-venv/bin/python`：torch 2.4.0+cpu、ultralytics 8.4.250、onnx 1.16.1、onnxruntime 1.19.2；Torch-Pruning 源码 clone `/home/yang/rknn232/t19_src/Torch-Pruning` @`14600cf6` |

权重 SHA256（lab `/hd_2t/lj/t19/weights/`，均为 FP32 `.pt`）：

| 权重 | SHA256 |
|---|---|
| `yolo26n-seg.pt` | `361fbfabab285c3237700b6bb91d7ecfa602cd945fffda8dbe1242829b71e73f` |
| `yolo26s-seg.pt` | `3da1d83e31caec96f9300eb4064f4f62882c133c7c264d63dfe61a7c197837a4` |
| `yolo26m-seg.pt` | `16b636f04e8fb6a325b3370f22dc5e5535ff473e384f4d041fd28d788f6ee9f5` |
| `yolo26n-depth.pt` | `befed1b8561d8b2eaa66274b070cdfc9c44853bda6d6d62a04759f9383af74e9` |
| `yolo26m-depth.pt` | `c0ff310571f0f159436e95a2a4fa3f8c40e1fbf36fac66a211347bd189990165` |

## 2. 数据 readiness（无评测精度，校准集不适用）

| 数据 | 状态 | 位置/说明 |
|---|---|---|
| COCO 16 图 smoke 集 | ✅ 可用 | lab `/hd_2t/lj/t19/data/coco16`：16 图、93 polygon、YOLO-seg 格式（`make_coco_tiny.py` 由 COCO val subset300 生成） |
| COCO val2017 300 子集 | ✅ 已同步 | lab `/hd_2t/lj/t19/data/coco300`（300 图 + annotation JSON；来自 x86 `/home/yang/rknn232/coco`） |
| NYU train 795 | ✅ 已同步 | lab `/hd_2t/lj/t19/data/nyu_train795`：RGB 795 + depth 795（x86 NYU official PNG，约 241MB） |
| NYU val 654 | ⚠️ 仅在 x86 | `/home/yang/rknn232/nyu_official/data/nyu-depth-png/{images,depth}/val`（未 rsync 到 lab；板端已有 val654） |
| **COCO train2017** | ❌ **blocked** | lab/x86 均无；`images.cocodataset.org` 从两台机器均 curl 000 超时；无 `annotations_trainval2017`。现有替代仅 coco128-seg（x86，128 图，7.6MB）与 val 子集 |
| **机器人域帧** | ❌ **缺失** | lab/x86 未发现机器人域帧，需从板端/机器人侧采集同步 |
| NYU 其他获取途径 | 记录 | lab 可访问 `horatio.cs.nyu.edu/.../nyu_depth_v2_labeled.mat`（200），必要时可生成 Eigen split；当前 x86 已有 train795/val654 PNG |

## 3. 结构化剪枝 smoke（Torch-Pruning DepGraph）

脚本：`tools/npu/yolo26/train/prune_smoke.py`；CPU 上执行（不占 GPU）；输入 FP32；`round_to=16`、`min_channels=64`；**head root 全部保护（Segment26/Depth 输出通道不变）**；阈值/校准不适用（未量化）。

### 3.1 DepGraph 对 YOLO26 的限制（失败/阻塞记录，非编造）

- DepGraph 构建：n-seg 544 nodes、n-depth 360 nodes，CPU 约 0.4s。
- `BasePruner.get_all_groups()` 在 PSABlock 注意力 root 卡死：`model.10.m.0.attn.qkv/pe`、`model.22.m.0.1.attn.qkv/pe` 单组 >60–100s 不返回（4/144 个 Conv root 超时）。
- 手工 DepGraph group 对 C3k2/C2PSA 的依赖修复不完整：`prune_seg_n_ratio0.10_all_safe_failed.json` 中参数降 12.57% 但 forward 失败（`model.13.cv1.conv` group 只剪 `m.0.cv3`，留下 split/conv 输入不匹配：weight [32,64,1,1] 期望 64，实得 56）；`model.10.cv1` group 漏 qkv 输入修复。
- 结论：完整 Backbone/Neck（C3k2/C2PSA）剪枝需自定义依赖修复或 YAML width 方案；本轮采用保守 **plain Conv + SPPF root scope**。

### 3.2 可复现结果（plain root scope：7 层 `model.3/5/7/17/20.conv` + `model.9.cv1/cv2.conv`）

| 模型 | ratio | 参数 before → after | 参数降幅 | 剪掉 out channels | 输出 contract | forward finite | 结论 |
|---|---:|---|---:|---:|---|---|---|
| YOLO26n-seg | 0.10 | 3,126,280 → 2,957,480 | 5.399% | 144 | 一致 | 是 | 可用（round16 粒度） |
| YOLO26n-seg | 0.15 | 3,126,280 → 2,957,480 | 5.399% | 144 | 一致 | 是 | 与 0.10 同结果（16 对齐取整） |
| YOLO26n-seg | 0.20 | 3,126,280 → 2,855,912 | 8.648% | 224 | 一致 | 是 | 可用 |
| **YOLO26n-seg** | **0.25** | **3,126,280 → 2,815,368** | **9.945%** | **256** | **一致** | **是** | **≈10% 档 smoke 通过** |
| YOLO26n-depth | 0.20 | 6,355,617 → 6,085,249 | 4.254% | 224 | 一致 | 是 | 可用 |
| YOLO26n-depth | 0.40 | 6,355,617 → 5,886,145 | 7.387% | 400 | 一致 | 是 | 可用 |
| **YOLO26n-depth** | **0.50** | **6,355,617 → 5,754,273** | **9.462%** | **512** | **`[1,1,192,192]` 一致** | **是** | **≈10% 档 smoke（激进）** |

- seg contract：before/after 均 `((det [1,116,8400], proto [1,32,160,160]), {one2many, one2one} 含 boxes/scores/feats/mask_coefficient/proto)` 完全一致；所有被剪层保持 16 的倍数（例如 n-seg ratio0.25：256→192、128→96、64→48、256→192；详见 JSON layer_log）。
- 剪枝后 checkpoint（仅存 lab，未入库）：`/hd_2t/lj/t19/logs/pruned_seg_n_p10.pt` sha `3c068eb402e7a88a0f55296a21d33367627c9f8cfa40ce0d4d96763cef23ba9b`；`pruned_depth_n_p10_r50.pt` sha `da6e53b63b55ac3cfeac41078cfd67ec0a5061c9d5814908102e22fa12d800cd`。
- 未测/限制：精度（mask AP50 / depth δ1、AbsRel）、板端/RKNN 延迟、RSS 均**未测**；depth ratio 0.5 对 64 通道 plain Conv 剪到 32 属激进档，需蒸馏恢复精度后才可比较。YAML width（0.23→−9.13% / 0.22→−11.94% 参数）仅 CPU 构建测过参数量，未做权重映射与 forward。

## 4. 蒸馏 smoke（GPU，RTX 3090）

脚本：`distill_smoke.py`；数据 `coco16`，batch=2（10 个 GT box），imgsz=640，2 iterations，AdamW lr=1e-4；损失 = Ultralytics `E2ELoss`（one2many+one2one seg 任务损失）+ `0.5×` P3/P4/P5 neck 特征 MSE（1×1 投影 projector）+ `0.1×` 输出 MSE（one2many/one2one 的 boxes/scores/mask_coefficient/proto，共 6 项）。teacher `yolo26m-seg`，student `yolo26n-seg` 或剪枝 student。无校准/无阈值口径（未评测精度）。

| student | iter0→iter1 total loss | task / feat / out（iter1） | grad_norm | step 时间（warm） | GPU 峰值分配 / reserved | backward |
|---|---|---|---:|---:|---|---|
| `yolo26n-seg` | 31.61 → 21.09 | 17.54 / 1.079 / 30.13 | 273.3 | 0.493 s（iter0 11.50 s 含预热） | 1278.1 / 1400.0 MB | ✅ |
| `pruned_seg_n_p10`（−9.945%） | 33.87 → 20.31 | 16.54 / 1.081 / 32.29 | 315.2 | 0.695 s（iter0 4.88 s） | 1264.3 / 1386.0 MB | ✅ |

- neck 特征形状：teacher `[2,256,80,80]`、`[2,512,40,40]`、`[2,512,20,20]`；student `[2,64,80,80]`、`[2,128,40,40]`、`[2,256,20,20]`；projector 参数 16640 / 66048 / 131584。
- 结论：任务损失 + 特征蒸馏 + 输出蒸馏可反传，剪枝后的 student checkpoint 可直接加载并蒸馏（特征/输出形状与 teacher 对齐；head 契约不变）。显存约 1.3GB（b200 级短实验口径，不是板端 RSS）。
- 未测：mAP/δ1 精度、收敛、完整训练时间、RKNN INT8 导出与板端延迟/RSS。

## 5. 复现命令

脚本已在 worktree `tools/npu/yolo26/train/`，并同步到 lab `/hd_2t/lj/t19/scripts/`；一键运行：

```bash
ssh lj@10.99.16.13 'bash /hd_2t/lj/t19/scripts/run_smoke.sh'
```

单条命令（示例）：

```bash
# 剪枝：n-seg 10% 档（plain root scope）
ssh lj@10.99.16.13 '/hd_2t/lj/t19/venv/bin/python -u /hd_2t/lj/t19/scripts/prune_smoke.py \
  --model /hd_2t/lj/t19/weights/yolo26n-seg.pt --ratio 0.25 --imgsz 640 \
  --round-to 16 --min-channels 64 --root-scope plain --device cpu \
  --out /hd_2t/lj/t19/logs/prune_seg_n_p10.json --save /hd_2t/lj/t19/logs/pruned_seg_n_p10.pt'

# 蒸馏：m-seg teacher -> pruned n-seg student，2 iters
ssh lj@10.99.16.13 'CUDA_VISIBLE_DEVICES=3 /hd_2t/lj/t19/venv/bin/python -u \
  /hd_2t/lj/t19/scripts/distill_smoke.py \
  --teacher /hd_2t/lj/t19/weights/yolo26m-seg.pt --student /hd_2t/lj/t19/weights/yolo26n-seg.pt \
  --student-checkpoint /hd_2t/lj/t19/logs/pruned_seg_n_p10.pt \
  --data-root /hd_2t/lj/t19/data/coco16 --imgsz 640 --batch 2 --iters 2 --lr 1e-4 \
  --device cuda:0 --out /hd_2t/lj/t19/logs/distill_seg_m_to_pruned_gpu.json'
```

## 6. 原始证据文件（`../raw/ablation/wp5_gpu_readiness/`）

- `environment_lab.json`、`data_readiness.json`
- `prune_seg_n_ratio0.10_plain.json`、`ratio0.15_plain.json`、`ratio0.20_plain.json`、`ratio0.25_plain_p10.json`
- `prune_seg_n_ratio0.10_all_safe_failed.json`（DepGraph C3k2/C2PSA 依赖不完整导致 forward 失败的证据）
- `prune_depth_n_ratio0.20_plain.json`、`ratio0.40_plain.json`、`ratio0.50_plain.json`
- `distill_seg_m_to_n_gpu.json`、`distill_seg_m_to_pruned_n_p10_gpu.json`

## 7. 仍缺/阻塞

1. **COCO train2017** 缺失且 lab/x86 无法访问 images.cocodataset.org；需外部下载/代理同步后才能在 GPU 上做真正的 10/20/30% 档训练与精度评测。
2. **机器人域无标注帧**尚未采集/同步。
3. GPU 为多人共享（100% util），仅适合短 smoke；完整训练需排期或专用卡。
4. DepGraph 对 YOLO26 C3k2/C2PSA 支持缺陷未修复：当前剪枝只覆盖 plain Conv+SPPF（7 层），head 主体未剪；后续要扩大剪枝预算需修复依赖图或改用 YAML width-scaled student + 权重迁移/蒸馏。
5. 精度/延迟/内存门槛（seg AP50≥56.07、depth δ1≥0.78、RSS≤256MB 等）在本轮**未测**，不能据此判断候选达标。
