# STM32F407VE：命令行构建与 J-Link 调试

本说明以 `stm32/self-prj` 的 CMake Debug preset 为唯一固件入口。它先保证生成物可重现，再分开记录烧录、GDB 与 RTT 的硬件验收；**构建成功不代表固件已烧入板子或真机验收通过**。

## 构建 Debug ELF

在仓库根目录执行：

```sh
cd stm32/self-prj
cmake --preset Debug
cmake --build --preset Debug -j 4
arm-none-eabi-size build/Debug/self-prj.elf
```

ELF 固定输出到 `stm32/self-prj/build/Debug/self-prj.elf`。这套流程使用 `CMakePresets.json` 选择 Ninja、`cmake/gcc-arm-none-eabi.cmake` 交叉工具链和 Debug 编译类型。不要从仓库根目录调用 CMake preset，也不要以 `cmake -S . -B build` 代替 preset。

2026-12-14 VMware 验证结果：82/82 编译/链接步骤成功；`text=121840`、`data=568`、`bss=37704` 字节；ELF 为 2,370,252 字节。构建目录被 git 忽略。它是该次构建的本地证据，不是可归因到提交的校验标识。

## J-Link 连接参数

本机安装版本为 J-Link V10.12。板卡目标为 `STM32F407VE`，接口 `SWD`，速率 `4000 kHz`。工具入口：

```text
/home/yang/.local/bin/JLinkExe
/home/yang/.local/bin/JLinkGDBServer
/home/yang/.local/bin/JLinkRTTLoggerExe
/home/yang/.local/bin/arm-none-eabi-gdb
```

实际 GDB Server 文件由 `JLinkGDBServer` 符号链接到 `JLinkGDBServerCLExe`。探针序列号 `602717758` 已记录在本轮本机检查中；通常连接一支探针时可省略显式序列号。

## 烧录验收

用户之前报告曾通过 J-Link 烧录/调试，但当前仓库没有成功烧录所用的 Commander 命令文件或可复核原始日志。因此本说明不伪造一条“已验证”的批处理命令。烧录会擦写目标 MCU Flash；请先确认这是可写的 STM32F407VE、确认当前固件已备份或可重建，并将 J-Link Commander 的成功命令和完整输出记录下来，随后才把实际成功步骤固化为自动化命令文件。

烧录验收必须对上述 Debug ELF 执行下载和 verify，并确认输出显示编程、校验成功；然后由用户复位运行并确认预期启动/RTT 信息。J-Link Commander V10.12 的本机 `?` 帮助确认：`LoadFile <FileName>, [<Addr> (.bin only)]` 支持 `*.elf`，`ExitOnError EoE <1/0>` 可控制命令文件遇错退出。对 ELF 直接使用 `LoadFile`；对 `.bin` 才需要地址参数。一个待用户确认后执行的命令文件模板是：

```text
EoE 1
LoadFile /绝对路径/stm32/self-prj/build/Debug/self-prj.elf
Reset
Go
Exit
```

该模板尚未在目标 MCU 上执行；`LoadFile` 的编程后校验和命令文件退出码仍须以用户实际输出为准。不要在未确认目标型号、供电和可恢复路径前运行它。

## GDB Server 与 GDB

启动服务端（占用已连接的 J-Link 与 TCP 2331）：

```sh
/home/yang/.local/bin/JLinkGDBServer -device STM32F407VE -if SWD -speed 4000 -port 2331
```

另一终端连接 ELF 并执行基本检查：

```sh
cd stm32/self-prj
/home/yang/.local/bin/arm-none-eabi-gdb build/Debug/self-prj.elf
```

在 GDB 提示符输入：

```gdb
target remote :2331
monitor halt
info registers
break main
continue
bt
```

退出 GDB 后停止 GDB Server。曾有用户报告该 CLI 路径完成过 halt、寄存器/回溯、reset/run，但本轮没有重新执行完整硬件调试验收。

## RTT Logger

固件中的 RTT 控制块符号 `_SEGGER_RTT` 位于 `0x2000878c`（当前构建；每次重编译可能移动，采集前用 `arm-none-eabi-nm build/Debug/self-prj.elf | grep _SEGGER_RTT` 取当前地址）。Logger 支持显式目标、接口、速率、探针与 RTT 地址/搜索范围/通道等参数；V10.12 本机帮助可这样查看：

```sh
/home/yang/.local/bin/JLinkRTTLoggerExe -?
```

本机帮助确认的选项为 `-Device`、`-If`、`-Speed`、`-USB`、`-RTTAddress`、`-RTTSearchRanges`、`-RTTChannel` 与输出文件名。实际采集命令需用户基于连接中的探针确认，并把产生的 RTT banner/日志保存为验收证据；不要同时开启争用同一探针的 J-Link 会话。

## 运行时标定与 CAN 协议 v5（2026-12-15）

### 标定表与 Flash 持久化

- 运行时标定表 `CalibConfig`（`Core/Inc/calib.h`）包含 4 路舵机轴 `center_us/min_us/max_us/us_per_deg_x100/min_deg_x100/max_deg_x100`，以及 `wheel_diameter_x100/gear_ratio_x100/encoder_lines/wheelbase_x100/track_width_x100`。SERVO1 保留未用；tilt=SERVO2、pan=SERVO3、steer=SERVO4。
- 默认值：tilt 1455/940/1970 µs、20.60 µs/°、±25°；pan 1400/700/2100 µs、17.50 µs/°、±40°；steer 1435/660/2210 µs、31.00 µs/°、±25°；轮径 65.00 mm、减速比 30.0、编码器 13 线、轴距 218.00 mm、轮距 195.00 mm。
- Flash 记录位于 Sector 7 `0x08060000`，`CalibRecord` 80 字节：magic `0x43414C31`、version `0x0001`、length 68、`CalibConfig`、CRC32。`calib_init()` 先装载默认值，再校验 magic/version/length/CRC32 与参数范围；任何一项失败都回退默认值。启动 RTT 会打印 `CALIB: loaded defaults|flash (...)`。
- `calib_save()` 擦除 Sector 7 后按 32 位字编程（不是 doubleword：RTOS 中断落在 doubleword 两次写之间会触发 PGS/PGA，实测保存失败），每次编程短暂关中断，写后回读比较并复位数据缓存。保存失败时 0x206 的 value 返回诊断位：bits0-3 阶段（unlock/erase/program/memcmp）、bits4-7 编程索引、bits8-15 FLASH_SR 低 8 位、bits16-31 sector error；RTT 同时打印 `CALIB: flash ...`。
- 擦写前暂停舵机扫描与 CAN RX；恢复时把擦写期间硬件 FIFO 里的帧重新送入环形缓冲（E-stop engage 会被锁存，过旧的运动帧由命令年龄过滤丢弃），不会把急停丢掉。0x206 回复在 TX 邮箱满时进入重试队列，避免主机超时。

### CAN v5 帧

| ID | 方向 | DLC | 内容 |
|---|---|---|---|
| `0x104` CalibCmd | 主机→MCU | 8 | `[0]` opcode：1=SET、2=GET、3=SAVE、4=DEFAULTS、5=RAW_SERVO、6=SESSION、7=END；`[1]` param_id 或 raw axis（1=tilt、2=pan、3=steer）；`[2..5]` int32 LE 值/脉宽；`[6]` seq；`[7]` flags=0x01 |
| `0x105` SteerTest | 主机→MCU | 4 | `[0..1]` int16 LE 角度（×100）；`[2]` seq；`[3]` flags=0x01 |
| `0x206` CalibReply | MCU→主机 | 8 | `[0]` result：0 OK、1 UNKNOWN_PARAM、2 INVALID_VALUE、3 FLASH_ERROR、4 REJECTED_MOVING、5 BAD_FRAME、6 NOT_ACTIVE；`[1]` opcode echo（1..7 或 8）；`[2]` param/axis；`[3]` seq；`[4..7]` int32 LE：SET/GET 为存储原始值，RAW/STEER 为实际脉宽，SAVE/DEFAULTS/SESSION/END 为 0（SAVE 失败时为诊断位） |

参数 ID：1..6 tilt（center_us, min_us, max_us, us_per_deg_x100, min_deg_x100, max_deg_x100），7..12 pan 同序，13..18 steer 同序，19 轮径×100，20 减速比×100，21 编码器线数，22 轴距×100，23 轮距×100。

校验：脉宽整数 500..2500，`min_us+20 <= center_us <= max_us-20`；`us_per_deg` 带符号，绝对值 5.00..300.00（负值表示角度增加时脉宽减小）；`min_deg ∈ [-90,-1]`、`max_deg ∈ [1,90]`；底盘范围 10..500 mm、1..1000、1..1000 线、10..2000 mm、10..2000 mm。**不要求** `max_deg*|us_per_deg|` 必须落在当前脉宽跨度内：标定按单字段逐个改（先中位、再斜率、再限位），输出始终被 `[min_us,max_us]` 限幅，转向/云台按限幅后的实际脉宽反算实际角度，因此暂时不可达的命令限位是安全的。若强行保留跨字段一致性，默认表恰好在上界，改 `center_us` 就会被拒绝（实测 `SET center=1450` 返回 INVALID_VALUE），所以已移除。

### 会话与安全门禁

- `SESSION` 启动/续期；**非活动会话启动前**必须 `calib_idle_safe()`：两轮实际速度 |v|≤20 mm/s，且 E-stop 激活 / 速度命令超时 / 最后一次 0x101 为零；否则返回 REJECTED_MOVING。
- 800 ms 内没有 SESSION/RAW_SERVO/STEER_TEST 成功活动自动结束；结束时清 raw 标志、转向回中、云台写标定中位（即使云台被主机 disabled 也强制回中）、保持/恢复制动。会话期间忽略 0x101 运动与 0x103 云台；RTT `motor`/`steer` 命令被拒绝并提示 `calibration active`。
- 会话启动会 `motor_control_latch_estop()`；会话中 E-stop release 不释放电机锁（只在非会话时释放）；会话结束且 CAN E-stop 未激活时按原逻辑释放。
- `RAW_SERVO` 允许 `min_us-60..max_us+60`（并限制 500..2500），`STEER_TEST` 按标定表限幅并返回实际脉宽；`SET` 允许会话内或 idle-safe；`GET` 始终允许。
- 启动时序：`servo_init()` 先把所有舵机引脚拉低并保持输出暂停，`rtt_console_init()`/`imu_init()`/`imu_calibrate_gyro()` 完成后再调用 `servo_start()`；`servo_start()` 在启动 TIM13 前先写首帧 CCR=tilt 中位，清计数器/标志，然后启动 Base/OC 中断。启动 RTT 打印 `SERVO: outputs muted until startup completes` 与 `SERVO: scan started at calibrated centers (...)`。这避免上电瞬间舵机电源未稳/首脉冲毛刺导致的云台偶发杂音；真实总供电仍需复验。

### 上位机工具

板端（先 source ROS 与 gateway 工作区）使用 `tools/robot_calibration.py`（同步脚本会复制到 `/home/cat/work/robot-can-gateway/robot_calibration.py`）：`status/dump/get/set/enter/exit/servo/steer/save/defaults`。ROS 参数为 `tilt.*`、`pan.*`、`steer.*`、`chassis.*`（共 23 个），服务 `/calibration/command` 类型 `robot_can_gateway/srv/CalibCommand`。网关启动后逐个 GET 同步 MCU 参数；启动时显式 override 的参数在同步后 SET 回 MCU；MCU 复位后自动重新同步；交互式 `ros2 param set` 先校验再 SET，MCU 拒绝/超时自动回滚；`defaults` 会清除主机 override 并以 MCU 默认值回填 ROS 参数。

标定操作顺序（架空、E-stop 或零速）：

1. `enter`；用 `servo steer <µs>` 以 10–20 µs 步进找前轮机械限位/直行中位（默认 1435 只是起点，不是必须值），留 20–50 µs 余量写 `steer.min_us/max_us`，直行中位写 `steer.center_us`；用 `steer <deg>` 核对方向与 `steer.us_per_deg` 符号，用 `steer.min_deg/max_deg` 限制软件角度。
2. 云台 pan/tilt 同样用 `servo pan|tilt <µs>` 找中位/限位，测角度设 `us_per_deg` 与 `min_deg/max_deg`。
3. 实测轮径、轴距、轮距、减速比、编码器线数写入 `chassis.*`。
4. `save` 写入 Flash；断电/复位后 `status`/`dump` 读回确认 `CALIB: loaded flash`；`defaults --yes` 可恢复默认（不自动保存），再 `save` 才落盘。
5. `exit` 确认转向/云台回中、后轮保持制动；低速直行/原地转校验里程计与转向方向。

## 当前验收状态

- 命令行 Debug 构建：通过（2026-12-14，82/82；2026-12-15 多次修复后通过）。最终 `text=131896 data=616 bss=37856`（含运行时标定与启动舵机静音，FLASH 132572 B / RAM 38472 B）。
- J-Link CLI 工具发现及参数查询：通过；V9.3 Plus（S/N 602717758）SWD 连接、VTref≈3.29V。
- 当前 ELF 的烧录与 verify、复位运行：通过（2026-12-15，`LoadFile` Program & Verify O.K.，RTT 启动日志显示 motor/imu/cantx/cmd/rtt 任务与 CAN 初始化启动）。
- GDB 断点采集：仍待单独执行；RTT 采集已通过（`docs/workflow/evidence/2026-12-15/`）。
- 2026-12-15 栈修复：`rttTask` 栈 192*4→512*4（实测栈溢出，PC 停在 `vApplicationStackOverflowHook`），`cantxTask` 栈 192*4→384*4（高水位仅 17 words）；0x205 状态帧改为发送成功才更新 `last_status`，邮箱满时下一轮重试。
- 2026-12-15 可靠性自检修复（J-Link 供电）：运行时统计 32 位回绕（`CYCCNT>>14` + 64 位累计，百分比恢复 89% IDLE）；cmdTask 改单一 5ms 通知节拍、IMU 超时重锚定；RTT 控制台参数零初始化+缺参 usage 提示；`cmdTask` 栈 256*4→512*4（RTT 解析实测仅剩 6 words）；栈溢出/malloc 失败/HardFault 等带 RTT 与保留诊断；IMU DMA 句柄 volatile/迟到通知清理；`rtt_scope_output()` 接入 cmdTask（J-Scope ch1 4304 字节实测）；堆 16488/16224 无泄漏。
- 复位敏感点：网关持续发送时 MCU 复位会触发 RX FIFO 溢出（fault=2、E-stop latched）；这是 fail-closed 预期，经 `/emergency_stop false` 重新握手后恢复（实测 flags=0x04 fault=0 state=RELEASED）。
- 2026-12-15 18:xx 总供电状态四个现象的处理（J-Link 供电下改完并烧录验证，真实执行器动作待开总供电确认）：
  - IMU：实测 I2C2 DMA 卡在 BUSY（`HAL_I2C_Mem_Read_DMA` 轮询、CR2 BUSY 置位、`imuTask` 占 88% CPU），按用户授权改回阻塞式 `imu_read_6axis()`（10 ms 超时），总线 BUSY/非 READY 时 `HAL_I2C_DeInit + MX_I2C2_Init` 后丢弃本次样本；实测 `imuTask` 88%→12%，IDLE 82%，无栈/堆异常。
  - 后轮零速未锁定：`motor_apply()` 零输出由两路 PWM=0（coast，滑行）改为两路 100%（IN1=IN2=1，8870 慢衰减制动），E-stop/超时/零速均走该路径（真值表依据 DRV8870/SA8870 双输入 H 桥：IN1=IN2=0 coast、IN1=IN2=1 brake）。
  - 舵机抖动：TIM13 中断优先级 6→4（高于 CAN/I2C/SPI/DMA 的 5；该 ISR 不调用 FreeRTOS API），更新 ISR 先写 CCR 再拉高引脚并跳过已过比较点的脉冲，避免被抢占/迟到时输出整时隙长脉冲；中位保持实车标定值 SERVO2=1455、SERVO3=1400、SERVO4=1435 µs，`us_per_deg` 改为中位到最近机械限位的跨度。
  - OLED 切屏/碎片：`rttTask` 500 ms 周期打印大段栈/堆/运行时统计并全屏刷新；改为 1 Hz 检查、仅显示值变化才重绘，整帧 1024 B 用一条 CS 低电平事务（先发 0x21/0x22 水平地址窗口）发送，替代 u8g2 分页 8 次传输。实测 RTT 下 OLED 刷新不再与 I2C 忙等叠加（显示效果待总供电/上电确认）。
- 2026-12-15 运行时标定（CAN v5）：固件构建/烧录/RTT 通过；`0x104/0x105/0x206` 实测 GET/SESSION/RAW/STEER/SET/END/DEFAULTS/SAVE 全部符合预期（`docs/workflow/evidence/2026-12-15/can-calib-raw-test.log`）；Flash Sector 7 读回 `43414C31 00440001 ... C85E6B74`（`jlink-flash-sector7.txt`）；复位后 RTT 打印 `CALIB: loaded flash` 并加载 1435 µs（`rtt-calib-boot.log`）；J-Link 读到会话中 `s_pulse` pan=1550/steer=1500、raw 标志置位，退出后回 1400/1435（`jlink-calib-pulse.txt`）。网关 `colcon build`、`can_protocol` CTest、板端 CLI 全链路通过（`gateway-calib-build.log`、`cli-calibration-session.log`、`cli-defaults-persist.log`、`gateway-calib-run.log`）。
- 2026-12-15 运行时标定待总供电实车复验：舵机真实机械限位/直行中位/方向、云台启动杂音是否消失、轮径/编码器线数实测值、低速里程计与转向方向。J-Link 供电下已验证的是寄存器/脉宽/协议/Flash，不是舵机实际动作。
- 开启总供电前按 `docs/workflow/practices/004-stm32-freertos-reliability-debugging.md` 的「总供电开启前检查清单」执行：架空、E-stop 先置位、测舵机脉宽、低速验证编码器/电机方向、PID 逐级调、回归急停/超时/断线。

CAN 位时序来源为 `stm32/self-prj/Core/Src/can.c`：PCLK1 42 MHz、Prescaler 14、BS1 4 TQ、BS2 1 TQ、SJW 1 TQ，对应名义速率 500 kbit/s、采样点约 83.3%。位时序计算不替代 MCP2515 与 STM32 的双向隔离台架验收。
