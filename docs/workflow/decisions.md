# 决策记录：LubanCat-5 V1 迁移验收

## D-2026-12-14-01：最小 CAN 网关先端到端跑通
- **状态**：已采纳（取代原先按系统各层繁琐串行验收的首轮安排）
- **背景**：用户明确希望先用 J-Link 调试 STM32，同时把 ROS 2 上位机提升到 Jazzy 并在板端远程构建、运行、调试；首个闭环限定为 CAN gateway，先跑通再优化。
- **决定**：优先以 `stm32/self-prj` 的当前协议为权威，修正/核实 ROS 端契约，板端 MCP2515 配好后做真实双向 CAN 与 ROS 话题验证。雷达、导航及其余外围不进入首轮闭环。
- **理由**：先得到最短可运行系统，减少跨功能相互依赖，同时不牺牲安全协议。
- **影响**：板端已存在 ROS 2 Jazzy，但当前运行时 SPI0 disabled、没有 MCP2515 SPI device 或 CAN interface；需要官方 BSP 路线提供有效 overlay，再由用户部署。

## D-2026-12-14-02：最终 BSP 按用户指定 LubanCat-SDK 流程重建
- **状态**：已采纳；官方仓库内容与正式构建步骤待审阅；当前板端 6.1.172 来源仅保留为背景
- **决定**：最终目标 BSP 来源为 `https://github.com/xiahang10/LubanCat-SDK.git`；SDK 单独版本锁定并复现，项目只维护可审查的板级配置差量及构建/部署/回退指引。当前板端 6.1.172 的来源不再阻挡 CAN 网关联调，也不代表最终部署基线。
- **理由**：使用用户指定的官方流程形成统一最终 BSP，同时保持项目差量可审查、可重放。
- **历史证据**：归档 snapshot manifest commit `5ebf20b970d8bc2d9961bf9163779471a5ae2f64`，kernel revision `32112b00d20a7b72b59ad21b068c1541da6fc0d2d`、版本 `6.1.99`。只作为旧版本背景，不作为目标部署产物。
- **下一步**：审阅指定仓库的板型支持、构建入口和产物部署步骤；CAN 网关联调先在现有可用环境推进。

## D-2026-12-14-03：板端与硬件操作由用户执行
- **状态**：已采纳
- **决定**：用户执行板端写入、重启、内核/DTB安装、MCU烧录和真机验收；Lead 提供审查过的命令、备份、回退及每轮一个操作步骤。
- **理由**：保留用户对实际设备和不可逆动作的控制，并让实机证据由实际操作者提供。
- **影响**：Lead 不将板端只读 SSH 事实等同于安装成功；下一关以用户给回的原始输出为判据。

## D-2026-12-14-04：Linux 外设生产路径优先复用内核驱动
- **状态**：已采纳
- **决定**：使用现有 MCP2515 等内核驱动，项目自有 DTS、内核配置差量及验收；教学型从零重写另立实验任务，不阻塞机器人功能。
- **理由**：优先验证设备树、总线、电气连接和数据链；从零重写会扩大首轮变量并引入额外 ABI/维护风险。

## D-2026-12-14-05：CAN 首测的时序与安全边界
- **状态**：已采纳
- **决定**：两端名义速率均 500 kbit/s；每个控制器各用合法时序，不要求相同采样点。先做本地 loopback，再 MCP2515↔STM32 隔离台架，电机驱动断开；验证帧、急停 fail-closed、序号/超时和错误计数。
- **已知 MCU 参数**：PCLK1 42 MHz，Prescaler 14，BS1 4 TQ，BS2 1 TQ，SJW 1 TQ；`42MHz/(14×(1+4+1))=500000 bps`，采样点 `(1+4)/6=83.33%`。MCP2515 晶振 8 MHz 是控制器时钟，不是 CAN 位速率。
- **影响**：CAN 接口出现或 DTS 节点存在本身不算通信通过；必须有双向数据面及安全行为证据。

## D-2026-12-14-07：停止把归档 6.1.99 当作当前板生产源
- **状态**：已采纳
- **决定**：归档 LubanCat SDK snapshot 仅作为板级 DTS/overlay 参考，不用于构建或部署当前板的内核、模块或 DTB。板端运行 `6.1.172-1` 的内核包标为自定义 `linux-upstream`，没有可追溯的 APT 源/commit；启动分区 DTB、uEnv、overlay 也无 dpkg 归属。先取得确切 6.1.172 source/config/boot 生成源；若不可得，建立并锁定新的兼容基线，再安排任何板端部署。
- **理由**：6.1.99 与 6.1.172 的 ABI、配置和启动产物来源均未证明匹配；直接混用会使模块、设备树或启动链失配。
- **证据**：`docs/workflow/evidence/2026-12-14/sdk-board-package-provenance.txt`。
- **影响**：MCP2515 先利用板端现有 `CONFIG_CAN_MCP251X=m` 做只读配置/运行链核对；在来源门关闭前不构建或安装归档 SDK 产物。

## D-2026-12-14-08：当前 STM32 Debug 构建进入硬件验收待测
- **状态**：进行中
- **决定**：以 `stm32/self-prj` 的 Debug preset 生成物作为 J-Link 验收输入；构建已通过，烧录/verify、复位运行、GDB 断点和 RTT 采集必须由用户在当前探针和目标板上执行并保存原始输出。
- **证据**：`stm32/self-prj/README-debug.md`；构建结果为 82/82，`text=121840`、`data=568`、`bss=37704`，ELF 2,370,252 bytes。
- **影响**：在用户返回当前 ELF 的硬件证据前，J-Link 子任务和 CAN 台架门保持“进行中/待测”。

## D-2026-12-14-06：保留现存在途改动
- **状态**：已采纳
- **决定**：现存 357 项 staged 改动作为用户/项目在途工作保护；不执行 reset、整树覆盖或整树清理。迁移时先检查具体文件、调用方和目标假设，再按清晰写范围修改。
- **证据**：`docs/workflow/evidence/2026-12-14/repo-baseline.txt`。

## D-2026-12-15-01：CAN 链路实测修复集（板端 DTB/IRQ + STM32 栈 + mcp251x 驱动）
- **状态**：已采纳；板端验证通过
- **背景**：CAN 端到端闭环中实测发现三层独立故障：(1) U-Boot 实际未应用 uEnv overlay，SPI0 保持 disabled；(2) STM32 在 gateway 运行一段时间后停止遥测，J-Link 读取 PC 停在 `vApplicationStackOverflowHook`、当前 TCB 为 `rttTask`，`cantxTask` 栈高水位仅 17 words；(3) 0x205 状态帧在邮箱满时被丢弃（`drop_cnt=319`）；(4) `mcp251x` 的 DT 中断写为 `<14 2>`（edge falling），芯片脱离 normal 模式（CANSTAT=0x80 CANCTRL=0x87）后 `tx_busy` 永久粘住、中断静默。
- **决定**：
  - 板端启动 DTB 由基础 DTB + MCP2515 overlay 静态合并安装（备份 `pre-static-dtb-20261215-134622/`），并将中断从 `<14 2>` 改为 `<14 8>`（level-low）；
  - STM32 扩大 `cantxTask` 栈 192→384、`rttTask` 栈 192→512；0x205 改为发送成功才更新 `last_status` 并在下一轮重试；
  - `mcp251x` 驱动增加 100ms 周期看门狗：`tx_busy` 超 500ms 时检查芯片模式，若脱离 normal（CANSTAT REQOP 非 0 或 CANCTRL=CONF）则 `hw_reset` + `setup` + `set_normal_mode` 并清 `tx_busy`；已安装到 `/lib/modules/6.1.172/kernel/drivers/net/can/spi/mcp251x.ko`，原模块备份 `.bak-orig`；同时提供 debugfs `mcp251x/regs` 只读寄存器转储。
- **理由**：所有修复均基于实测寄存器/PC 现场，分别消除已验证的根因；电平触发符合 MCP2515 低有效 INT 引脚语义。
- **影响**：`can0` 500k 正常；遥测 0x201/202/203/204/205 稳定；E-stop 握手成功；零速 `/cmd_vel` 经 gateway 以 0x101 发出；偶发瞬时 ENOBUFS 来自 can0 `qlen=10` 满队列，未再导致链路失效。详细证据 `docs/workflow/evidence/2026-12-15/`。

## D-2026-12-15-02：下位机 RTOS 可靠性自检与修复（J-Link 供电阶段）
- **状态**：已采纳；J-Link 供电下实测验证
- **发现与修复**：
  - 运行时统计：`getRunTimeCounterValue()` 的 32 位 DWT 周期计数 25.57 s 回绕导致 FreeRTOS 丢弃区间、百分比出现 `IDLE 15938%`；改为 64 位累计 + `CYCCNT>>14`（约 10.25 kHz），实测 `IDLE 89%`；
  - 调度节拍：`vCommandDispatchTask` 混用 10 ms 通知等待与 `vTaskDelayUntil(5 ms)`；改为单一 5 ms `ulTaskNotifyTake`，`vIMUAcquireTask` DMA 失败后重锚定周期；
  - RTT 控制台：`cmd/a1/a2` 零初始化、检查 `sscanf` 返回值、缺参/非法索引输出 usage 并拒绝执行；
  - 实测解析缺参命令使 `cmdTask` 栈水位降到 6 words（1024 B 栈），故 `cmdTask` 栈扩为 512*4（2048 B），复测最低 262 words；
  - 故障诊断：栈溢出/malloc 失败钩子记录 `g_rtos_fault_code/g_rtos_fault_task` 并输出 RTT；`Error_Handler` 输出 LR；HardFault/MemManage/BusFault/UsageFault 输出异常栈帧与 CFSR/HFSR/MMFAR/BFAR（栈指针检查 RAM 范围）；
  - IMU DMA：`s_imu_task` 改 `volatile`，超时/错误路径清迟到通知；
  - `rtt_scope_output()` 原本无调用点，接入 cmdTask（10 ms 节流），实测 J-Scope ch1 输出 4304 字节。
- **未改变约定**：E-stop 期间网关仍以 20 Hz 发送 0x103 保活，协议未规定 E-stop 冻结云台；固件未加拦截，作为待用户确认的设计问题记录（若要 fail-closed 覆盖云台/转向需同步改网关与协议审计）。
- **证据**：`docs/workflow/evidence/2026-12-15/rtt-final-after-reliability-fixes.log`、`rtt-console-missing-arg-test.txt`、`final-bus-after-reliability-fixes.txt`、`gateway-final-after-reliability-fixes.log`、`rtt-scope-ch1-after-fix.bin`、`stm32-reliability-fixes.diff`；方法沉淀 `docs/workflow/practices/004-stm32-freertos-reliability-debugging.md`。

## D-2026-12-15-03：总供电现场四现象的下位机修复（IMU 阻塞读、8870 制动、舵机 PWM、OLED 整帧）
- **状态**：已采纳；J-Link 供电下构建/烧录/RTT 验证通过，真实执行器与屏幕显示待开总供电复验
- **触发**：用户 17:33 开总供电后报告：后轮不锁定、前轮转向不回正、云台抖动（俯仰最明显）、OLED 切屏频繁/碎片化。
- **现场证据（J-Link 只读）**：`imuTask` 运行时统计 88% CPU；PC 采样集中在 `HAL_I2C_Mem_Read_DMA` 的 BUSY 轮询；I2C2 CR2=0x182A、SR2 BUSY 置位；`hi2c2.State`/`hdma_i2c2_rx` 卡死。TIM13 软件 PWM 时基在跑（CNT/CCR1/s_slot 变化），`s_pulse` 位于 `0x20008688`。
- **决定**：
  1. IMU 采集按用户授权改回阻塞式 `imu_read_6axis()`（10 ms 传输超时），移除任务路径上的 I2C DMA/中断回调；每次读取前检查 `hi2c2.State==READY` 且 SR2 BUSY=0，否则 `HAL_I2C_DeInit + MX_I2C2_Init` 丢弃本样本，下一 4 ms 周期重试。实测 `imuTask` 88%→12%、IDLE 82%、堆 16488/16224、栈水位 motor 111/imu 170/cantx 205/cmd 382/rtt 309。
  2. 零输出（零速、E-stop、超时、初始化）`motor_apply()` 由 IN1=IN2=0（coast）改为 IN1=IN2=100%（CCR=PWM_PERIOD+1，整周期高电平，8870 制动），与 DRV8870/SA8870 双输入 H 桥真值表一致；旧 TB6612 工程同样是零速短接制动。改动只在 `motor.c` 的零输出分支，不改变正反向驱动。
  3. 舵机软件 PWM：TIM13 中断优先级 6→4（高于 CAN/I2C/SPI/DMA 的 5，且该 ISR 不调用 FreeRTOS API）；update ISR 先写 CCR 再拉高，避免抢占造成比较值滞后；若 CNT 已越过目标脉宽则跳过本时隙，避免输出整时隙长脉冲。中位保持实车标定值 SERVO2=1455/SERVO3=1400/SERVO4=1435 µs（不改成通用 1500），`us_per_deg` 改按中位到最近机械限位的跨度计算。
  4. OLED：`rttTask` 的 500 ms 周期不再每次都重绘，改为 1 Hz 且显示值无变化直接返回；重绘整帧用一条 CS 低电平事务（先发 0x21 0x00 0x7F + 0x22 0x00 0x07 水平窗口，再发 1024 B），替代 u8g2 的分页 8 次传输，避免撕裂。
- **理由**：I2C DMA 卡 BUSY 是 CPU 饥饿和 OLED 撕裂的直接上游根因；阻塞读带 BUSY 恢复把“卡死”收敛为丢一帧样本，可靠性优先且可复现。8870 制动是零速锁定缺失的最小修复。舵机与 OLED 的改动都只影响输出时序，不改协议/控制语义。
- **未决/待总供电复验**：舵机是否完全消除抖动、转向是否回到标定中位（若仍偏，需要重新标定安装角而不是改 1500）；OLED 实际显示与消隐效果；后轮制动锁止与驱动板发热。
- **证据**：`docs/workflow/evidence/2026-12-15/rtt-final-blocking-imu-oled-servo-fix.log`、`stm32-blocking-imu-brake-servo-oled.diff`、`rtt-imu-blocking-first.log`、`rtt-oled-fullframe.log`。

## D-2026-12-15-04：运行时标定表、前轮回正与启动舵机静音（CAN 协议 v5）
- **状态**：已采纳；J-Link 供电下固件构建/烧录/RTT/板端网关与 CLI 全链路验证通过；真实执行器动作待总供电复验
- **触发**：用户要求把 STM32 舵机/云台/前轮转向/底盘几何从编译期常量改为运行时标定，上位机可通过 CAN 与 ROS 参数下发并保存到 Flash；同时解决前轮不回正与偶发启动云台舵机杂音。
- **决定**：
  1. 新增 `Core/Inc/calib.h`、`Core/Src/calib.c`：23 个参数（tilt/pan/steer 各 6 个 + 轮径/减速比/编码器线数/轴距/轮距）。默认 tilt 1455/940/1970 µs、20.60 µs/°、±25°；pan 1400/700/2100 µs、17.50 µs/°、±40°；steer 1435/660/2210 µs、31.00 µs/°、±25°；轮径 65.00 mm、减速比 30.0、13 线、轴距 218.00 mm、轮距 195.00 mm。`servo.c`、`gimbal.c`、`ackermann.c`、`encoder.c` 改为从运行时表读取；`main.c` 在 `motor_control_init()` 前调用 `calib_init()`。
  2. Flash：Sector 7 `0x08060000`，80 字节 `CalibRecord`（magic `0x43414C31`、version 1、length 68、`CalibConfig`、CRC32）。启动先默认值再校验 magic/version/length/CRC/参数范围，失败回退默认值。`calib_save()` 擦除后按 32 位字编程、每次编程短暂关中断、写后回读并复位数据缓存；实测 doubleword 编程会被 RTOS 中断打断并触发 PGS/PGA（HAL ErrorCode=0x0A），故改用 word 编程。SAVE 失败时 0x206 value 返回诊断位（阶段/索引/FLASH_SR/sector error）。
  3. 协议 v5：`0x104` CalibCmd（opcode 1..7；参数 ID 1..23；int32 LE value；seq；flags）、`0x105` SteerTest（int16 角度×100、seq、flags）、`0x206` CalibReply（result/opcode/param/seq/value）。结果码 0 OK、1 UNKNOWN_PARAM、2 INVALID_VALUE、3 FLASH_ERROR、4 REJECTED_MOVING、5 BAD_FRAME、6 NOT_ACTIVE。0x103 解析放宽到 ±9000 厘度，由标定表限幅。
  4. 校验与安全：脉宽整数 500..2500 且 `min_us+20 <= center_us <= max_us-20`；`us_per_deg` 带符号、绝对值 5..300；`min_deg∈[-90,-1]`、`max_deg∈[1,90]`；底盘范围 10..500 mm、1..1000、1..1000 线、10..2000 mm、10..2000 mm。**移除跨字段一致性检查**：默认表恰好在上界，若要求 `max_deg*|us_per_deg| <= 可用脉宽跨度`，单改 `center_us`（如 1450）就会被拒绝，标定无法逐字段进行；输出始终限幅到 `[min_us,max_us]`，转向/云台按限幅后实际脉宽反算角度，安全由限幅保证。
  5. 会话：`SESSION` 启动前要求 idle-safe（两轮 |v|≤20 mm/s，且 E-stop 激活/命令超时/最后 0x101 为零），否则 REJECTED_MOVING；800 ms 无 SESSION/RAW/STEER 成功活动自动结束；会话启动锁电机、停阿克曼、转向/云台回中；会话中忽略 0x101 运动与 0x103 云台，RTT `motor`/`steer` 拒绝；会话中 E-stop release 不释放电机锁；结束时清 raw、转向回中、云台强制写标定中位（即使云台 disabled 也回中），按 CAN E-stop 状态保持/释放电机锁。`RAW_SERVO` 允许 min-60..max+60 并限制 500..2500；`STEER_TEST` 按表限幅并返回实际脉宽；`SET` 会话内或 idle-safe；`GET` 始终允许。
  6. 启动舵机静音：`servo_init()` 先拉低所有舵机引脚并保持暂停，等 `rtt_console_init()`、`imu_init()`、`imu_calibrate_gyro()` 完成后再 `servo_start()`；启动 TIM13 前先写首帧 CCR=tilt 中位、清计数器/标志，再启动 Base/OC 中断。RTT 打印 `SERVO: outputs muted until startup completes` 与 `SERVO: scan started at calibrated centers (...)`。针对“偶发启动云台杂音、轻动后消失”，让上电瞬间无脉冲、电源稳定后再从标定中位起振；真实总供电仍需复验。
  7. 可靠性细节：`calib_session_keepalive/raw/steer` 更新活动时间；`servo_resume_outputs()` 保留当前 `s_pulse`（含 raw）而非重置中位；`calib_rx_resume()` 把 Flash 擦写期间 FIFO 帧重新送入环形缓冲（E-stop engage 不丢，旧运动帧按年龄丢弃）；0x206 回复在 TX 邮箱满时排队重试；`calib_init()` 用 memcpy 读 packed record 消除 `-Waddress-of-packed-member`，`CalibRecord` 改为自然布局并静态断言 80 字节；`s_cfg` 的发布在 FreeRTOS 临界区内整体赋值（`calib_set_param`/`calib_restore_defaults`），编码器/舵机任务不会读到半更新的标定表。
  8. 网关：`can_protocol.hpp/.cpp` 增加 v5 帧编解码与 0x206 遥测识别；`can_interface.cpp` RX 过滤加 0x206；`kinematics` 运行期轮距/轴距；节点声明 23 个 ROS 参数（`tilt.*`/`pan.*`/`steer.*`/`chassis.*`），on-set 校验、SET 到 MCU、失败/超时回滚；启动逐个 GET 同步，启动 override 在同步后 SET；MCU 复位自动重同步；`/calibration/command` 服务（`robot_can_gateway/srv/CalibCommand`）支持 `enter/exit/servo_pulse/steer_deg/save/defaults/status`；会话期间拒绝 `/cmd_vel`、暂停 0x103、持续发零 0x101 与 200 ms SESSION 保活；`defaults` 清除主机 override 并以 MCU 默认值回填；`gimbal_cmd` 使用标定角度范围；`/joint_states` 使用标定转向限幅。单线程 executor 改为 2 线程 `MultiThreadedExecutor`，服务放在独立 Reentrant callback group，等待 0x206 时 100 Hz 定时器仍运行。
  9. 工具：`tools/robot_calibration.py` 支持 `status/dump/get/set/enter/exit/servo/steer/save/defaults`；`sync_build_can_gateway.sh` 同步网关与工具到板端并构建、跑 `can_protocol` CTest。
  10. 网关 CAN TX 抗抖动：板端 MCP2515 偶发 `hard_xmit called while tx busy` / `ENOBUFS`（can0 qlen=10）。`send_service_request` 对 0x104/0x105 发送最多重试 200 ms；`servo_pulse`/`steer_deg`/`exit`/`defaults` 在无回复时自动重发一次；校准会话期间不再发送 0x101（MCU 会话中本就忽略），降低队列压力。实测 10 次连续 `servo steer` + `steer -10` + `exit` 全部成功（`cli-servo-retry-test.log`）。
- **实测证据**：
  - 固件构建：`text=131896 data=616 bss=37856`，FLASH 132572 B（25.29%）、RAM 38472 B（29.35%），无 warning。
  - 原始 CAN：`can-calib-raw-test.log` 全部预期（GET 1435、SESSION OK、RAW 1500 OK、RAW 9999→2、STEER 0→1435、STEER -10→1125、STEER +30→2、SET 1445 OK、GET 1445、SET 2200→2、GET 仍 1445、END OK、RAW after END→6、SESSION/DEFAULTS/GET 1435/SAVE/END OK）。
  - Flash/重启：`jlink-flash-sector7.txt` 记录 `43414C31 00440001 ... C85E6B74`；`rtt-calib-boot.log` 打印 `CALIB: loaded flash (steer center=1435 us, wheel=65.00 mm)`；`jlink-calib-pulse.txt` 会话中 pan=1550/steer=1500、raw 标志置位，退出后回 1400/1435、raw 清零。
  - 网关：`gateway-calib-build.log` colcon build 与 `can_protocol` CTest 通过；`cli-calibration-session.log` enter/servo/steer/set/get/拒绝 2200/save/exit 全通过；`cli-defaults-persist.log` 复位后读回 1445、defaults 后 1435、save 后再复位仍 1435；`gateway-calib-run.log` 显示启动与复位后 `Calibration sync complete (23 MCU parameters)`；`cli-servo-retry-test.log` 连续 10 次原始脉宽与转向测试全部成功。
- **未决/待总供电**：真实舵机机械限位、直行中位、转向方向、云台启动杂音是否消失、编码器线数/轮径实测、低速里程计与转向方向；当前只验证了寄存器/脉宽/协议/Flash/网关，不把 J-Link 供电测试当作执行器实车验收。
