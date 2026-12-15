# 任务：鲁班猫 5 V1 机器人迁移与阶段验收闭环

## 调度安排
- **速记（一行）**：`Level 5 | 最短闭环：STM32 self-prj ↔ MCP2515/SocketCAN ↔ ROS 2 Jazzy robot_can_gateway；后续 BSP 按 LubanCat-SDK 官方流程重建 | 验证：协议源码核对+Jazzy 目标构建+用户控制硬件操作`
- **入口段**：最小 CAN 网关端到端闭环；避免把雷达、导航和后续外设验收耦合进首轮。
- **覆盖段**：协议字段/速率核对、gateway Jazzy 构建运行、J-Link 固件调试、MCP2515/CAN 双向实测；其余系统迁移另行排期。
- **审计深度 / 验证范围**：当前优先用源码差异定位不互通原因，再做板端只读检查、目标构建和真实 CAN 往返；用户执行板端写入/重启与 MCU 烧录。
- **时间盒与节奏**：不以板端当前 Linux 6.1.172 来源作为策略阻塞；最终 BSP 目标为用户指定的 `https://github.com/xiahang10/LubanCat-SDK.git` 官方流程。当前先解决 ROS gateway 与 `stm32/self-prj` 的遥测/控制契约，并确认板端 MCP2515 尚未在运行时枚举。
- **并行 / 组队**：Lead 负责路线、仓库文档与配置审计；用户亲自进行板端写入/重启/镜像操作、MCU 编译烧录及所有真机验收。J-Link 本机准备可与 SDK 只读溯源并行；不并发占用用户的硬件操作。
- **记录位置**：本任务书、`docs/workflow/board.md`、`docs/workflow/decisions.md`、`docs/workflow/audit/ROBOT-2026-12-14.md`、`docs/workflow/evidence/2026-12-14/`。
- **重新调度条件**：板端镜像/SDK 版本关系与假设不符；硬件接线或验收标准改变；遇到配置写入/恢复风险；同一故障两次未解决；用户改变目标或时间安排。
- **优先级依据**：用户指定的 MCP2515/CAN 硬件门优先；先判明运行内核与官方 SDK 来源可避免错误构建/部署，是 DTS、驱动模块及回退安排的前置。J-Link 命令行闭环是 CAN MCU 验收的前置，可在不触碰板端时并行准备。
- **父任务 / 来源**：根任务；用户目标与后续确认的板型、ROS 2、MCU、雷达、CAN 和验收边界。

## 进展记录
- 2026-12-14 22:15 +08：板端内核包/headers 与启动分区产物首轮溯源完成；当前 6.1.172 source/config 和 boot DTB/uEnv 生成源未找到。参见 `docs/workflow/evidence/2026-12-14/sdk-board-package-provenance.txt`。
- 2026-12-14 22:21 +08：`stm32/self-prj` Debug 构建 82/82 成功；J-Link Commander V10.12 本机帮助确认 `LoadFile` 支持 ELF、`ExitOnError` 命令存在。真实烧录/复位/GDB/RTT 仍需用户执行。参见 `stm32/self-prj/README-debug.md` 与 `docs/workflow/evidence/2026-12-14/jlink-command-help.txt`。

## 目的
先用已存在的 `stm32/self-prj` CAN 固件、板端 MCP2515/SocketCAN 与 ROS 2 Jazzy gateway 完成端到端联调，再优化；不把雷达、导航等功能绑入首个闭环。源仓库在 VMware，目标板 LubanCat-5 V1（Ubuntu 24.04.5/aarch64，ROS 2 Jazzy）。最终 BSP 按用户指定的 `https://github.com/xiahang10/LubanCat-SDK.git` 官方流程重建；现运行内核版本不是当前网关联调的策略阻塞。用户保证实物接线正确，并亲自执行 MCU 烧录和板端写入/重启。

## 验收标准（可测）
- [ ] 任务板记录根目标、所有阶段依赖、主责、状态、断点、用时和证据；重要决策和原始基线都在仓库留档。
- [x] 当前板端内核/启动文件首轮只读溯源已留证；该来源不作为 CAN 联调门槛。最终 BSP 按用户指定的 LubanCat-SDK 官方流程重建，版本锁与构建/回退文档另行完成。
- [ ] 当前仓库提供清晰的 LubanCat 项目差量、可重复构建说明、最小部署/回退手册；当前 ATK 代码和旧目标文档不再成为 LubanCat-5 的误导入口。
- [ ] STM32 self-prj Debug 构建已通过；J-Link 烧录/校验/复位、GDB 停机/断点、RTT 输出仍待用户独立复现并锚定源码版本。
- [ ] MCP2515 的官方来源 DTS/overlay 与内核驱动配置在匹配 SDK 上构建通过；由用户安装后运行时 DT、SPI probe、驱动和 SocketCAN 逐层通过，且有回退方案。
- [ ] MCP2515 与 STM32 在隔离台架双向通信；两端名义位速率均为 500 kbit/s、控制器各自采用合法时序；协议、安全状态、急停、看门狗/超时有原始证据；电机驱动保持断开。
- [ ] `robot_can_gateway` 与 STM32 `self-prj` 的 CAN 契约一致；板端 ROS 2 Jazzy 定向构建成功，并在 CAN 接口可用后完成真实收发与 ROS topic/diagnostics 验证。YDLIDAR、底盘扩展、仿真和 SLAM/Nav2 不属于本轮首闭环。
- [ ] 后续 MPU6050/MIPI/摄像头等各自有独立 DTS/驱动 probe/原始数据/ROS 2 门；生产路径优先复用 Linux 内核驱动，教学型重写另立任务。
- [ ] 所有完结项有通过/失败判据、原始输出、构建版本锚点及必要的恢复证据；没有真机证据的功能明确标记未验收。

## 非目标
- 首轮不做全量刷机/Maskrom/eMMC 重写，不以未经证明的 SDK 替换板端系统。
- 不把正点原子 ATK SDK/DTS 当作 LubanCat-5 V1 的 BSP。
- 首轮不为了学习而从零重写 MCP2515 或常见 Linux 外设驱动；教学重写与生产验证隔离。
- 不先做 AI、PREEMPT_RT 或导航优化来掩盖尚未打通的硬件和数据链。
- 不覆盖/重置已有 staged 工作；`app/urdf/` 仅为参考，实际模型仍以原项目源路径为准。

## 约束与假设
- 用户已确认板型 LubanCat-5 V1、ROS 2 Jazzy、内核 `6.1.172`，MCP2515 外部晶振 8 MHz，STM32 使用 `stm32/self-prj`，首轮 CAN 断开电机驱动。
- 最终 BSP 使用用户指定的 `https://github.com/xiahang10/LubanCat-SDK.git` 官方流程；独立锁定 SDK 版本，仓库记录项目差量与构建/部署/回退经验。现有运行内核来源不挡本轮 CAN gateway 工作。
- 用户执行所有会写板端、重启、刷写、烧录的动作；Lead 只提供经核对的步骤与恢复路线并根据输出推进。
- 历史 LubanCat SDK snapshot 的 kernel commit 为 `32112b00d20a7b72b59ad21b068c1541da6fc0d2`、源码声明版本 6.1.99；它尚未证明与板端运行的 6.1.172 完全匹配。
- 板端当前活动 uEnv 指向缺失的 MCP2515 DTBO；运行时没有 MCP2515 SPI 设备或 CAN 接口。板端内核已有 `CONFIG_CAN_MCP251X=m`，模块 vermagic 与运行内核 `6.1.172` 相符。现存 `/boot/firmware/mcp2515.dts` 记录 SPI0 M1/CS0、GPIO4 IRQ、8 MHz 晶振，但需结合实际运行 DT、官方板卡源文件和实物接线进一步审定。
- 现有仓库基线包含约 357 个 staged 改动；不得 reset、清理或覆盖这些在途文件。

## 方案要点
- **结构设计（L1/L2）**：上游 SDK（版本源）与当前应用仓库（项目差量/验收工具）分离；硬件层按 boot/DT→驱动 probe→设备接口→原始数据→ROS 2 分层；STM32 固件独立经 J-Link；CAN 是两端共同边界；应用层按 gateway、雷达/TF、底盘/云台、导航顺序集成。
- **扩展与维护成本**：每个板级变更只落到 LubanCat overlay/config fragment 与脚本；SDK 版本更新按 manifest 锁定和差量重放验证。每个外设独立任务和证据目录，避免一份“整机通过”掩盖底层故障。
- **实现步骤**：①核对 `stm32/self-prj` CAN 位时序、帧契约与 ROS gateway 逐字段对应；②定向构建 ROS gateway 并验证源码协议；③用 J-Link 调试/烧录当前 MCU ELF（用户执行烧录）；④按官方 LubanCat-SDK 流程产出最终 BSP，并由用户部署 MCP2515 配置；⑤板端 Jazzy 构建、运行 gateway、双向观察 CAN 与 ROS topic/diagnostics；⑥记录可复用的远端开发调试步骤。其他功能另行推进。

## 影响面与风险
- **写范围（本轮初始化）**：仅 `docs/workflow/tasks/ROBOT-2026-12-14-migration-acceptance.md`、`docs/workflow/board.md`、`docs/workflow/decisions.md`、`docs/workflow/audit/ROBOT-2026-12-14.md`、`docs/workflow/evidence/2026-12-14/`。
- **后续配置写范围**：`sdk/lubancat/`（项目差量与 manifest lock）、SDK 获取说明、构建/部署/回退脚本与相应 README；具体文件在 SDK 溯源和逐项审计完成后单独定稿，不与当前初始化任务混写。
- **风险**：错误内核/模块 ABI 或 DTS 可造成板端无法启动/外设丢失；以只读核验、版本匹配门、逐文件备份和用户控制部署降低风险。CAN 首测电机驱动断开，异常立即停止并隔离。

## 验证方式
- **审计要点**：仓库在途变更状态；板端型号、内核包/镜像、启动配置、运行设备树、驱动 ABI；SDK manifest、分支/提交、版本输出与 DTS/overlay 构建入口；J-Link 可执行工具的真实路径；逐项追踪所有接受标准。
- **短测 / 等价门禁**：只读 `git status`/构建设置和 DTS/config 来源检查；目标平台构建及 ELF/DTBO 检查由相应子任务执行，版本变更后重验。
- **真机路径**：所有板端改写、重启、STM32 编译/烧录与硬件联调由用户执行；每道门先给单个安全动作，收回原始输出后判定是否继续。

## 回退方案
- 软件差量与源树分开，保留每个已验证 SDK lock；硬件侧在任何写入前读取并保存活动 uEnv、DTB、镜像/模块版本和启动介质事实，确认备份可读并为每个替换文件准备对应恢复命令。未完成此项，不安排用户写板。
- J-Link 失败时停止运行/电机相关测试，使用已知稳定 ELF 重烧或复位；具体指令先由命令行 runbook 对照 J-Link 版本审定。
- CAN 失控、错误计数持续增长或 bus-off 时，断开 CAN/电源，保持电机驱动断开，不推进 ROS 控制。
