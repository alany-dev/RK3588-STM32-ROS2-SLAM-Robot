# YOLO26 GPU 剪枝 + 蒸馏训练轨（WP5）smoke 记录

本目录是票 19 WP5 的 GPU 服务器（ai3090）环境、剪枝与蒸馏最小可行 smoke 脚本。**环境入口与工作规范以 [开发、板端验证与 GPU 训练环境](../../../../docs/development/DEVELOPMENT-ENVIRONMENTS.md) 为准：当前从本机用 `ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2` 连接，模型训练只在 GPU 执行，凭据不入库。** 下面的环境、测量与路径是 2026-12-24 票 19 的历史记录/smoke 证据，不是票 25 的领域训练结果；票 25 使用独立工作目录，不覆盖 `t19`。
结果与原始 JSON 在 `../results/ablation/wp5_gpu_readiness.md` 与 `../results/raw/ablation/wp5_gpu_readiness/`。

## 环境（2026-12-24 实测）

- GPU：4× RTX 3090 24GB，driver 580.196.07（driver CUDA 13.0），64 核 / 125GB RAM；运行 leave-one-out 时 4 卡均被他人的任务占用（util 100%，空闲显存 4.4–8.1GB），仅选空闲显存最大的卡做 2 iteration 短实验（峰值分配约 1.28GB）。
- 独立 venv：`/hd_2t/lj/t19/venv`（python 3.10.12）
  - torch 2.4.0+cu121 / torchvision 0.19.0+cu121
  - ultralytics 8.4.250
  - torch-pruning 1.6.1（pip 包；`torch_pruning.__version__` 报 1.6.0）
  - numpy 2.2.6（安装 ultralytics 时由 1.26.4 升级）、opencv-python 5.1.0.95、pyyaml/matplotlib/pandas
  - 安装源：`https://mirrors.cloud.tencent.com/pypi/simple/`（lab 上 pypi.org 不可达、tuna 403；aliyun/tencent/download.pytorch.org/github 可达）
- 没有改动 `/hd_2t/lj/envs` 或其他用户目录；所有权重/数据/日志在 `/hd_2t/lj/t19/`。
- 权重（lab `/hd_2t/lj/t19/weights/`，来自 vmware `/home/yang/rknn232/weights/`，yolo26m-seg.pt 由 Ultralytics assets 下载）：
  - `yolo26n-seg.pt` sha256 `361fbfabab285c3237700b6bb91d7ecfa602cd945fffda8dbe1242829b71e73f`
  - `yolo26s-seg.pt` sha256 `3da1d83e31caec96f9300eb4064f4f62882c133c7c264d63dfe61a7c197837a4`
  - `yolo26m-seg.pt` sha256 `16b636f04e8fb6a325b3370f22dc5e5535ff473e384f4d041fd28d788f6ee9f5`
  - `yolo26n-depth.pt` sha256 `befed1b8561d8b2eaa66274b070cdfc9c44853bda6d6d62a04759f9383af74e9`
  - `yolo26m-depth.pt` sha256 `c0ff310571f0f159436e95a2a4fa3f8c40e1fbf36fac66a211347bd189990165`
- x86 转换机（vmware，`/home/yang/rknn232-venv/bin/python`）：torch 2.4.0+cpu / ultralytics 8.4.250 / onnx 1.16.1 / onnxruntime 1.19.2。

## 数据 readiness

- lab `/hd_2t/lj/t19/data/coco16`：16 张 COCO val2017 图 + 93 个 polygon 的 YOLO-seg 小样本（`make_coco_tiny.py` 生成，仅 smoke）。
- lab `/hd_2t/lj/t19/data/coco300`：300 张 COCO val2017 + subset300/val2017 annotation JSON（从 x86 rsync；**不是 train2017**）。
- lab `/hd_2t/lj/t19/data/nyu_train795`：NYU train 795 的 RGB 795 + depth 795（从 x86 rsync，约 241MB）。
- NYU val654：仅在 x86 `/home/yang/rknn232/nyu_official/data/nyu-depth-png/{images,depth}/val`（未同步到 lab）。
- **COCO train2017：阻塞**。lab/x86 均无该数据；两台机器访问 `images.cocodataset.org` 均超时（curl 000），且没有 `annotations_trainval2017`。现有可用的只有 coco128-seg（x86，7.6MB）与 val 子集。
- **机器人域帧：缺失**。lab/x86 均未发现机器人域无标注帧，需要从板端/机器人侧采集同步。

## 剪枝 smoke 结论

脚本：`prune_smoke.py`（Torch-Pruning DepGraph）。

1. **DepGraph 对 YOLO26 的完整支持不成立（已实测，记录为限制）**：
   - DepGraph 构建本身快（n-seg 544 nodes / n-depth 360 nodes，CPU ~0.4 s）。
   - 但 `BasePruner.get_all_groups()` 会卡在 PSABlock 注意力 root（`model.10.m.0.attn.qkv/pe`、`model.22.m.0.1.attn.qkv/pe`），单组 >60–100s 不返回；4/144 个 Conv root 超时。
   - 即使手工只对 CV 分支 root 用 DepGraph group，`C3k2/C2PSA` 的 split/residual/attention 依赖不完整：
     - `model.13.cv1.conv` group 只剪了 `model.13.m.0.cv3`，留下 `model.13.m.0.cv1` 输入 64 vs split 输出 56，forward 报 `weight [32,64,1,1] expected input ... 64, got 56`；
     - `model.10.cv1.conv` group 剪了 PSABlock proj/ffn 却漏 qkv 输入；
     - 证据 JSON：`prune_seg_n_ratio0.10_all_safe_failed.json`。
2. **可用的保守方案（默认 `--root-scope plain`）**：只用 DepGraph 剪顶层 plain Conv 与 SPPF 的 7 个层（`model.3/5/7/17/20.conv`、`model.9.cv1/cv2.conv`），**排除 head（Segment26/Depth）作为 root**（head 输出通道不变），head 输入通道由 group 自动跟随；`round_to=16` 保持通道 16 对齐。
   - `YOLO26n-seg`：ratio 0.25 → 参数 3,126,280 → 2,815,368（**−9.945%**），输出 contract 完全一致（det `[1,116,8400]`、proto `[1,32,160,160]`、one2many/one2one dict 键与形状不变），输出全 finite；saved `/hd_2t/lj/t19/logs/pruned_seg_n_p10.pt` sha `3c068eb4…`。
   - `YOLO26n-depth`：ratio 0.50 → 参数 6,355,617 → 5,754,273（**−9.462%**），输出 contract `[1,1,192,192]` 不变，finite；saved `/hd_2t/lj/t19/logs/pruned_depth_n_p10_r50.pt`。
   - 注意：这是保守层集合，ratio 0.5 对 depth 的 plain Conv 属激进档（64→32/128→64 等），精度未测；Segment26/Depth head 参数大部分保留，因此全模型 10% 以上幅度的剪枝仍需修复 C3k2/C2PSA 依赖或采用 YAML width 缩放方案。
3. **备选未完成项**：从 YAML 改 `width_multiple`（0.23 → −9.13% 参数、0.22 → −11.94%）只做了 CPU 建构与参数量检查，没有做预训练权重映射/蒸馏/contract forward。

## 蒸馏 smoke 结论

脚本：`distill_smoke.py`（Ultralytics `YOLODataset` + `E2ELoss` 任务损失 + P3/P4/P5 neck 特征 MSE（1×1 projector）+ one2many/one2one 输出 MSE）。

- 配置：teacher `yolo26m-seg`，student `yolo26n-seg` 或剪枝后 `pruned_seg_n_p10.pt`；数据 `coco16`，batch=2，imgsz=640，2 iterations，AdamW lr=1e-4，w_feat=0.5，w_out=0.1；选空闲显存最大的 GPU（3 号卡）。
- 两条路径均 **backward 成功**（grad_norm > 0，任务+特征+输出 3 项损失都有梯度）：
  - n-seg student：iter1（warm）total 21.09 = task 17.54 + 0.5×feat 1.079 + 0.1×out 30.13（6 个输出项）；step 0.493s；峰值分配 1278.1 MB / reserved 1400.0 MB。
  - pruned n-seg student：iter1 total 20.31 = task 16.54 + 0.5×feat 1.081 + 0.1×out 32.29；step 0.695s；峰值分配 1264.3 MB / reserved 1386.0 MB。
- 形状：teacher neck feats `[2,256,80,80],[2,512,40,40],[2,512,20,20]`；student `[2,64,80,80],[2,128,40,40],[2,256,20,20]`；projector 参数 `16640/66048/131584`。
- 仅验证可反传/显存/时间；**精度、收敛性、RKNN 导出/板端延迟均未测**。没有做校准（剪枝/蒸馏不涉及量化校准）。
- 原始记录：`distill_seg_m_to_n_gpu.json`、`distill_seg_m_to_pruned_n_p10_gpu.json`。

## 复现命令

```bash
# 从本机执行（已同步脚本到 GPU 的 /hd_2t/lj/t19/scripts/）
ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2 'bash /hd_2t/lj/t19/scripts/run_smoke.sh'

# 单独运行剪枝（例：n-seg 10% 档，plain root scope）
ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2 '/hd_2t/lj/t19/venv/bin/python -u /hd_2t/lj/t19/scripts/prune_smoke.py \
  --model /hd_2t/lj/t19/weights/yolo26n-seg.pt --ratio 0.25 --imgsz 640 \
  --round-to 16 --min-channels 64 --root-scope plain --device cpu \
  --out /hd_2t/lj/t19/logs/prune_seg_n_p10.json --save /hd_2t/lj/t19/logs/pruned_seg_n_p10.pt'

# 单独运行蒸馏 smoke（GPU，2 iters）
GPU=3
ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2 "CUDA_VISIBLE_DEVICES=$GPU /hd_2t/lj/t19/venv/bin/python -u /hd_2t/lj/t19/scripts/distill_smoke.py \
  --teacher /hd_2t/lj/t19/weights/yolo26m-seg.pt --student /hd_2t/lj/t19/weights/yolo26n-seg.pt \
  --data-root /hd_2t/lj/t19/data/coco16 --imgsz 640 --batch 2 --iters 2 --lr 1e-4 --device cuda:0 \
  --out /hd_2t/lj/t19/logs/distill_seg_m_to_n_gpu.json"
```

## 文件

- `make_coco_tiny.py`：从 COCO val subset 生成 16 图 YOLO-seg smoke 集（修正 category_id → 连续类映射）。
- `prune_smoke.py`：DepGraph 手动 group 剪枝；`--root-scope plain` 为当前安全方案，`safe` 会暴露 C3k2/C2PSA 依赖断裂（已记录失败 JSON）。
- `distill_smoke.py`：teacher/student/剪枝 student 的任务+特征+输出蒸馏 smoke。
- `run_smoke.sh`：lab 侧一键复现。
- 结果汇总：`../results/ablation/wp5_gpu_readiness.md`。
