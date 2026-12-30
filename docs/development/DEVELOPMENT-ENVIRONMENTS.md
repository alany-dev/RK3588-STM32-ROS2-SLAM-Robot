# 开发、板端验证与 GPU 训练环境

更新：2026-12-27。本文是后续代码开发、板端验证、模型训练及工单状态口径的环境约定；总规格和开发手册引用本文。

## 1. 三地分工

| 环境 | 入口 | 负责 | 不作为 |
|---|---|---|---|
| 本机开发仓库 | 当前本机 checkout | 所有源码、脚本、配置、文档与工单的编写；Git 分支、worktree、提交、审查和证据归档 | 板端硬件/实时性能验收环境，模型训练环境 |
| RK3588 板端（LubanCat-5） | `ssh -i ~/.ssh/robot_can_gateway_lubancat_ed25519 cat@192.168.188.6` | 编译本机同步过去的代码、运行测试、真实硬件/浏览器/性能验收 | 源仓库或正式代码编辑处 |
| GPU 服务器（ai3090） | `ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2` | 模型领域微调、剪枝、蒸馏/KD、PTQ/QAT、GPU 评测及相关训练实验 | ROS 2 节点集成、RK3588 板端验收 |

**所有代码与模型脚本在本机修改并提交。** 板端与 GPU 上的代码、临时补丁、日志和产物都是执行副本或证据；不得只改远端副本后把状态记为已完成。若为排障在远端临时改动，先把最终改动带回本机仓库并重新同步验证。

- 本机若具备某些工具，可以做语法、静态检查和纯逻辑预检；本机结果不能替代板端编译、硬件能力、实时性或性能结论。
- SSH 用户和主机如上，2026-12-27 已在本机配置两把专用 Ed25519 密钥，日常同步和训练直接走密钥认证；维护者提供的登录密码只作首次装机/恢复时的备用认证，仅在线下交互使用。**不得把明文密码、私钥或 token 写入规格、工单、文档、脚本、提交或证据 JSON。**
- 2026-12-27 只读核对：两个入口均可达、可认证；板端 hostname 为 `lubancat`（Linux aarch64），GPU hostname 为 `ai3090`（Linux x86_64，4×RTX 3090）。这只证明当时连通，不代表 GPU 有空闲算力或板端硬件已恢复。

### SSH 密钥与日常用法（本机已配置，2026-12-27）

| 用途 | 本机私钥（仅本机 `~/.ssh`，0600） | 公钥安装位置 | 公钥指纹 |
|---|---|---|---|
| RK3588 板端 | `~/.ssh/robot_can_gateway_lubancat_ed25519` | `cat@192.168.188.6:~/.ssh/authorized_keys` | `SHA256:hi05nd/QyBOLJpK2Ordv/HL9ioG0/k7GY1fPLaRA4S8` |
| GPU 训练 | `~/.ssh/robot_gpu_ai3090_ed25519` | `lj@192.168.188.2:~/.ssh/authorized_keys` | `SHA256:kcsNfZnX/32xOJjUYPpotsWAOeLsdojzN+K9Rho99jU` |

两把均为无口令专用密钥，便于板端脚本 `BatchMode=yes` 和 GPU 非交互任务；只把 `.pub` 公钥追加到目标用户，未复制任何私钥到仓库或远端。本机 `~/.ssh/known_hosts` 已记录两台主机；`ssh-keygen -lf <pub>` 可核对指纹。

```bash
# 板端同步（脚本自动使用默认私钥）、仅同步、交互登录
bash tools/sync_code_to_board.sh
bash tools/sync_code_to_board.sh --sync-only
ssh -i ~/.ssh/robot_can_gateway_lubancat_ed25519 cat@192.168.188.6

# GPU 交互登录或执行单条训练命令（当前工作目录见各实验记录）
ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2
ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2 'nvidia-smi -L'

# 从本机向 GPU 独立工作目录传小规模脚本/配置（大文件按实验单独管理）
rsync -avz -e "ssh -i $HOME/.ssh/robot_gpu_ai3090_ed25519" \
  tools/npu/yolo26/train/ lj@192.168.188.2:/hd_2t/lj/<experiment>/scripts/
```

- 板端脚本默认读取 `~/.ssh/robot_can_gateway_lubancat_ed25519`，无需修改；换机器/换密钥时用 `ROBOT_BOARD_KEY` 显式指定。GPU 命令显式带 `-i`，不依赖隐式的默认身份。
- 2026-12-27 验证结果：两把密钥均以 `BatchMode=yes`、`IdentitiesOnly=yes`、禁用密码认证方式成功登录；`tools/sync_code_to_board.sh --sync-only` 使用新板端密钥同步成功。该次只验证免密与同步，没有执行完整板端编译/测试或 GPU 训练。
- 重新装机的顺序：在本机生成专用密钥（建议 `ssh-keygen -t ed25519 -f <path> -C <用途标识>`）→ 用维护者线下凭据把 `.pub` 追加到对应用户 `~/.ssh/authorized_keys` 并保持权限 → 记录 host key → 用 `BatchMode` 验证。轮换时按公钥注释定位并替换旧公钥；私钥一旦泄露，立即从远端 `authorized_keys` 删除对应公钥并重新生成。

## 2. RK3588：同步、编译与验证

板端代码同步统一使用仓库根的 [`tools/sync_code_to_board.sh`](../../tools/sync_code_to_board.sh)，本质是 rsync over SSH。不得用 base64、逐文件 scp 或在板端重新手写代码代替同步。

```bash
# 本机仓库根目录：默认同步 + 构建 + 运行音频/能力 smoke gtest
bash tools/sync_code_to_board.sh

# 仅同步，不构建、不跑测试
bash tools/sync_code_to_board.sh --sync-only
```

- 默认目标为 `cat@192.168.188.6:/home/cat/work/robot-webrtc`，可用 `ROBOT_BOARD_WORKSPACE` 指定带脚本工作区标记的其他隔离目录。同步后以 Jazzy 环境 `colcon build --packages-select robot_webrtc`，默认只自动运行 `test_audio|test_capabilities`；其他集成、gtests、浏览器或性能验收需在板端同步后的工作区继续显式执行，并保存命令与结果。
- 脚本把 `app/src/`（全部 7 个工作区包：`robot_webrtc`、`robot_calibration`、`robot_bringup`、`robot_can_gateway`、`robot_description`、`robot_sim`、`robot_ydlidar`）、`web/`、`tools/webrtc/`、`tools/npu/yolo26/models/`（到板端 `models/`）、`deploy/board/` 和 `deploy/vps/` 同步到板端隔离工作区；不包含 `.scratch/`、`.git/`、worktree 元数据、本机 `deps/` 或 GPU 代码。
- 脚本使用 `ssh -i "$BOARD_KEY"`、`BatchMode=yes`，默认寻找本机可读的 `~/.ssh/robot_can_gateway_lubancat_ed25519`；新机器需先准备该私钥或让 `ROBOT_BOARD_KEY` 指向可用私钥。交互式密码登录不能代替脚本要求的免交互认证。
- 板端隔离工作区由 `.dsh-robot-webrtc-workspace`（v2）标记；脚本会 `rsync --delete` 更新其同步树。板端验收脚本运行后产生的原始 JSON/日志/模型从板端取回本机，写入工单引用的证据路径；关闭或推进工单时在本机可查，不能只留在远端临时目录。

## 3. GPU：模型训练与回传

- **模型相关的训练、微调、剪枝、蒸馏/KD、量化校准/QAT/PTQ 与 GPU 评测都在 `lj@192.168.188.2` 执行**，从本机用 `ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2` 连接；不在本机或 RK3588 上训练。
- 从本机把所需脚本、配置和清单同步到 GPU 的独立工作目录（如 `/hd_2t/lj/...`）；大数据集、虚拟环境、基础权重、checkpoint 与长时间日志留在 GPU 存储，不入 Git。票 19 的历史 smoke 资产在 `/hd_2t/lj/t19/`；票 25 应使用并登记自己的工作目录，不覆盖历史实验。
- 每次实验在本机工单或研究笔记登记：GPU 主机、工作目录、代码/配置版本或 SHA、数据与 checkpoint 路径/SHA、运行命令、指标及限制。可入库的摘要 JSON、配置、评估报告与模型 manifest/SHA 必须取回本机；最终要给票 26/板端使用的导出模型也必须有明确取回路径和 SHA。
- [`tools/npu/yolo26/train/`](../../tools/npu/yolo26/train/) 下的票 19 记录与结果是 2026-12-24 的历史证据；后续票 25 实验按本文入口执行，不沿用历史 IP 或把 smoke 结果当作领域训练结果。

## 4. worktree、进度与关闭口径

- worktree 是本机 Git 的工作树，**不是同步单位**。同步脚本只上传当前调用它的 checkout 的受管目录；`.git`、分支登记与未提交改动不会随 rsync 到板端或 GPU，也不会从旧机器自动出现在本机。
- 开工（认领、写入进度）前先确认本机存在实际可访问的 worktree/分支，且相对 `main` 有真实工作内容。只有分支名、远端旧 worktree 登记或一条“开始实施”记录，不构成交付。
- 若登记的 worktree 在本机不存在、分支仍与 `main` 同提交且没有本机可核对的代码/数据/结果，工单退回未认领的待做状态，进度重置为 0%；用新的进度/评论记录回退原因，保留旧条目为历史，不改写成“已经实现”。已合入 `main` 且有本机证据的关闭票不回退。
- 关闭票要求本机有实际代码/文档提交，以及对应验证证据：板端编译/测试/性能结果，或 GPU 训练/评测摘要与产物 SHA。未同步到本机、不可从当前仓库复核的远端口头结论，不足以支撑关闭。

本机 `.scratch/` 的规格和工单是状态源；它目前被 `.gitignore` 排除，不随 Git 推送。交接、备份或迁移工作区时必须单独保留它，不能假设板端、GPU 或远端 Git 已保存工单状态。
