# STM32 FreeRTOS 下位机：J-Link 供电下的自检、可靠性修复与复现方法

> 适用场景：总供电关闭、仅 J-Link 给 STM32F407 供电时，对鲁班猫5 V1 机器人下位机（`stm32/self-prj`）做基础调试、可靠性自检和回归验证；也用于后续总供电架空测试前的准备。
> 日期：2026-12-15；配套证据：`docs/workflow/evidence/2026-12-15/`。

## 为什么能只用 J-Link 供电调试

- 总供电关闭时，J-Link 通过 VTref/3.3V 给 STM32F407 逻辑供电；RK3588 主控板单独供电，MCP2515/can0 与 STM32 CAN1 之间的逻辑链路仍然可用。
- 电机、舵机的动力电源来自总供电，关闭状态下即使固件输出 PWM 也不会运动，适合任务调度、CAN 协议、传感器和栈/堆等可靠性验证。
- 禁用项：不要发布非零 `/cmd_vel`，不要在 RTT 控制台执行 `m1/2/all` 非零速度、`gimbal`/`steer` 等改变执行器的命令（无害但也无意义）；只做零速命令和状态读取。

## 复现用工具与入口

```sh
# 构建（VMware）
cd /home/yang/projects/robot/RK3588-STM32-ROS2-SLAM-Robot/stm32/self-prj
cmake --build --preset Debug -j 4
arm-none-eabi-size build/Debug/self-prj.elf

# 查找本次 ELF 的 RTT 符号地址（每次重编都会变）
arm-none-eabi-nm build/Debug/self-prj.elf | grep -E ' (_SEGGER_RTT|_acDownBuffer|_acUpBuffer)$'

# 烧录（VMware，J-Link V9.3 Plus，SWD 4000 kHz）
cat > /tmp/flash.jlink <<EOF
EoE 1
LoadFile /home/yang/projects/robot/RK3588-STM32-ROS2-SLAM-Robot/stm32/self-prj/build/Debug/self-prj.elf
Reset
Go
Exit
EOF
/home/yang/.local/bin/JLinkExe -device STM32F407VE -if SWD -speed 4000 -autoconnect 1 -CommanderScript /tmp/flash.jlink

# 抓取 RTT 遥测（VMware；一次只开一个 J-Link 会话）
/home/yang/.local/bin/JLinkRTTLoggerExe -Device STM32F407VE -If SWD -Speed 4000 \
  -RTTChannel 0 -RTTAddress <_SEGGER_RTT 地址> /tmp/rtt.log

# 板端 can0 + gateway 回归（鲁班猫5；注意只发零速）
sudo -k ip link set can0 type can bitrate 500000 restart-ms 100 loopback off listen-only off
sudo ip link set can0 up
cd /home/cat/work/robot-can-gateway
source /opt/ros/jazzy/setup.bash && source /home/cat/work/robot-can-gateway/install/setup.bash
nohup ros2 run robot_can_gateway can_gateway_node > /tmp/gw.log 2>&1 &
timeout 5 ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"
timeout 5 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"
timeout 3 candump -t A can0
```

## 本次自检确认的缺陷与修复（可复用结论）

### 1. DWT 运行时统计时基 25.5 s 回绕 ⇒ 百分比失真（IDLE 15938%）

- **症状**：RTT 周期输出 `=== RUNTIME ===` 中 `IDLE 15938%`、`cantxTask 485%` 等明显超过 100% 的值。
- **根因**：`getRunTimeCounterValue()` 返回 `DWT->CYCCNT / (SystemCoreClock / 1000000UL)`。DWT CYCCNT 是 32 位内核周期计数，168 MHz 下 **25.57 秒**回绕一次；回绕时 FreeRTOS 在 `vTaskSwitchContext()` 里因 `ulTotalRunTime > ulTaskSwitchedInTime` 不成立而丢弃该段时间，任务计数器却保留累计值，百分比严重偏大。代码注释写的“约 71 分钟回绕”也不对（微秒只是缩小数值，不改变回绕周期）。
- **修复**（`Core/Src/freertos.c`）：软件累计 `CYCCNT` 差值到 `uint64_t s_rt_cyc_accum`（正确处理 32 位回绕），返回 `s_rt_cyc_accum >> 14`（约 10.25 kHz，满足 FreeRTOS “≥10× tick” 要求，32 位回绕约 4.85 天后才会发生）；`configureTimerForRunTimeStats()` 由内核在启动调度器时调用，显式初始化 DWT。
- **验证**：修复后 RTT 摘要 `IDLE 89% / imuTask 3% / cantxTask 2% / motorTask 1% / cmd/rtt <1%`，合计正常；见 `rtt-final-after-reliability-fixes.log`。

### 2. `vTaskDelayUntil` 与事件等待混用 ⇒ 追赶忙循环（cmdTask / imuTask）

- **症状**：cmdTask（优先级 33，高于 imu/cantx/rtt）空闲等待 10 ms 通知后，`vTaskDelayUntil(5 ms)` 的 `xLastWakeTime` 已过期，`vTaskDelayUntil` 直接返回；只要没有新帧通知，就会在 10 ms 等待后立刻返回，实际变成 10 ms 周期；收到帧时绕过 5 ms 节流立即处理。更糟的是，一旦被更高优先级任务持续抢占或 IMU 超时 10 ms，追赶循环会连续无延迟返回，形成 CPU 忙循环。
- **根因**：`ulTaskNotifyTake(pdMS_TO_TICKS(10))` 已经完成“等待事件或超时”，再叠加 `vTaskDelayUntil(&xLastWakeTime, 5 ms)` 是双时钟源，`xLastWakeTime` 不会随事件提前唤醒更新。
- **修复**（`Core/Src/freertos.c`）：cmdTask 改为仅用 `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5))` 节拍；IMU 任务在 DMA 读取失败（超时 10 ms 超过 4 ms 周期）时重新锚定 `xLastWakeTime = xTaskGetTickCount()`，避免恢复后连续追赶。

### 3. RTT 控制台缺参/非法命令使用未初始化缓冲区

- **症状**：输入 `gimbal`（无参数）会走到 `atof(a2)`，而 `a1/a2` 从未初始化（`sscanf` 未写满时残留栈垃圾）；`kp`/`all`/`m1` 缺参同样有风险，可能给 PID/电机写入随机值。
- **修复**（`Core/Src/rtt_console.c`）：`cmd[16]`、`a1[16]`、`a2[16]` 零初始化；检查 `sscanf` 返回值；缺参/未知电机索引时打印 `usage: ...` 并返回；新增 `cmd_pid_arg()` 统一校验 `all`/索引/数值。实测注入 `gimbal\r` 输出 `usage: gimbal <pan> <tilt> | gimbal center`（`rtt-console-missing-arg-test.txt`）。
- **实测发现**：解析缺参命令时 `cmdTask` 栈水位降到 6 words（1024 B 栈），说明 RTT 的 `sscanf`/`printf` 会吃约 480 B 栈。随后把 `cmdTask` 栈从 256*4 扩到 512*4；重建后空闲水位 382~397 words，注入缺参命令后最低 262 words（原为 6），见 `rtt-final-after-reliability-fixes.log`、`rtt-console-missing-arg-test.txt`。

### 4. 栈溢出 / malloc 失败 / HardFault 静默死循环，无法定位

- **修复**：
  - `vApplicationStackOverflowHook` 记录故障任务名到全局 `g_rtos_fault_task`、`g_rtos_fault_code=1`，用最小 `SEGGER_RTT_WriteString` 输出（避免在已溢出栈上再用 printf 大缓冲）；
  - `vApplicationMallocFailedHook` 记录 `g_rtos_fault_code=2`，输出堆 free/min；
  - `Error_Handler` 输出 `LR`（返回地址）后停中断；
  - `HardFault/MemManage/BusFault/UsageFault` 通过 `fault_report()` 输出 `EXC_RETURN`、栈帧 PC/LR/PSR、R0-R3/R12、CFSR/HFSR/MMFAR/BFAR，并对栈指针做 RAM 范围检查（避免损坏的 SP 导致二次故障）。
- **意义**：J-Link 断下来时可以直接读 `g_rtos_fault_code`/`g_rtos_fault_task`，或看 RTT 最后一行。

### 5. J-Scope 波形函数 `rtt_scope_output()` 从未被调用

- **症状**：帮助/头文件写“ch1/ch2 波形 10ms 始终输出”，但全仓库无调用点，RTT channel 1/2 永远无数据。
- **修复**：在 cmdTask 5 ms 循环里调用 `rtt_scope_output()`（函数内部按 10 ms 节流）。验证：J-LinkRTTLogger 抓 ch1 得到 4304 字节（`rtt-scope-ch1-after-fix.bin`）。

### 6. IMU DMA 超时后的迟到通知与共享句柄（已由阻塞式替代）

- **后续结论（2026-12-15 总供电现场）**：I2C2 DMA 实测仍会卡在 `HAL_I2C_Mem_Read_DMA` 的 BUSY 轮询（CR2 BUSY 置位、`imuTask` 88% CPU、主循环饥饿并连带 OLED 撕裂），与任务节拍/栈无关。按用户授权改回阻塞式 `imu_read_6axis()`（15 字节传输超时 10 ms）：读取前检查 `hi2c2.State == READY` 且 SR2 BUSY=0，否则 `HAL_I2C_DeInit + MX_I2C2_Init` 丢弃本样本，下一 4 ms 周期重试。实测 `imuTask` 12%、IDLE 82%。DMA 读取如后续恢复，须先在 48 MHz I2C 时钟/总线仲裁上做独立验证，不能直接替换回任务路径。
- **复用判据**：传感器读取如果只是“得到一次数据”，优先阻塞式、短超时；只有在实测确认总线不会粘 BUSY、且 ISR/任务交互经过抖动测试后，才用 DMA + 通知。

### 7. OLED 刷新与 I2C 忙等叠加导致切屏/碎片

- 现象：总供电后 OLED 内容频繁跳变、文字残缺，同时 `imuTask` 占 88% CPU。
- 根因链：IMU DMA 卡 BUSY → `imuTask` 忙等抢占 CPU/SPI 时序 → `rttTask` 每 500 ms 的 `u8g2_ClearBuffer + SendBuffer`（8 个页传输）与大量 RTT 格式化叠加 → 画面撕裂、读不出。
- 修复：IMU 改阻塞式后 CPU 恢复（`imuTask` 12%/IDLE 82%）；OLED 刷新降到 1 Hz 且仅在显示值变化时重绘；整帧 1024 B 以一条 CS 低事务发送（先发 `0x21 0x00 0x7F`、`0x22 0x00 0x07` 水平地址窗口），替代 u8g2 分页 8 次传输。修改在 `Core/Src/oled.c`、`Core/Src/freertos.c`。

### 8. 8870 半桥零速不锁定

- 现象：总供电后后轮断电即滑行/松开，不定住。
- 根因：`motor_apply()` 零输出把 IN1/IN2 两路 PWM 都设 0；对双输入 H 桥（DRV8870/SA8870 系列）IN1=IN2=0 是 coast（高阻），不是 brake。
- 修复：零输出（含 E-stop、超时、初始化）改为两路 compare=PERIOD+1（TIM1 PWM1 模式 CNT<CCR，PERIOD+1 才保证整周期恒高；CCR=PERIOD 会在每周期留 1 tick 低电平毛刺），IN1=IN2=高对应 slow-decay brake；真值表：10/01 驱动、00 coast、11 brake。改动在 `Core/Src/motor.c`，需总供电架空确认轮子锁止且不发热。

## 自检排除项（查过、确认健康）

- 堆：`xPortGetFreeHeapSize=17512`、`xPortGetMinimumEverFreeHeapSize=17248`（修复前后），当前 16488/16224（cmdTask 栈扩容后），无泄漏；`vTaskGetRunTimeStats` 每 500 ms 的临时 malloc 有足够余量。
- 栈水位（words，当前最终构建）：`motor 111`（总 192）、`imu 171`（256）、`cantx 205`（384）、`cmd 382`（512）、`rtt 304`（512）。
- 中断优先级：CAN/I2C/DMA/EXTI/SPI 为 5，`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`（允许 FromISR）；TIM13 为 6、HAL 时基 TIM6 为 15、PendSV 为 15，符合规则。
- CAN 协议 500 kbit/s 位时序、ID 过滤（16-bit list: 0x101/0x102/0x103）、0x205 邮箱满重试、E-stop token/BOOT 握手逻辑保持原约定，未改动。
- E-stop 期间云台/转向不冻结：网关每 20 Hz 仍发 0x103 保活，协议审计未约定 E-stop 冻结云台，所以**没有**在固件里拦截 0x103；记为待用户决策项。

## 总供电开启前检查清单（架空车辆）

1. 保持轮子架空；先确认 J-Link 断开或仅监控，避免与动力回路共地干扰。
2. 上电顺序：主控上电 → 总供电 → 确认无异常电流/舵机猛打；先不接电机电源或让 E-stop 处于 ENGAGED。
3. 检查舵机：用逻辑分析仪/示波器测 SERVO2/3/4 脉宽（TIM13 时隙 6.667 ms，50 Hz 帧；中位 SERVO2=1455、SERVO3=1400、SERVO4=1435 µs 为实车标定值，不要改成 1500；范围见 `servo.h`），确认无毛刺/抖动；若静置抖动，先排查舵机死区/供电纹波，再改软件 PWM 或加死区保持。软件 PWM 已做的防护：TIM13 ISR 优先级 4（高于总线中断 5，且 ISR 内不调用 FreeRTOS API）、先写 CCR 再拉高、CNT 已越过比较点时跳过该脉冲。
4. 检查编码器与电机方向：低速 `m1/m2` 或 `/cmd_vel` 小速度，确认 ACTUAL 符号与轮子方向一致、M1 右/M2 左一致；不一致先改硬件接线或方向符号，勿改协议。
5. PID 与限幅：默认 Kp=4、Ki=0（`motor_control_set_pid_params` 当前只接受 Ki=0）、Kd=0.01、Kff=1.24；`PWM_MAX_DUTY=60%`；`PWM_MIN_DUTY=5%`。用 RTT `kp/kd/kf/status` 逐级调，不直接上高速。
6. 安全链路回归：E-stop 触发（`/emergency_stop true`）、250 ms 指令超时、CAN 断线、总供电急停按钮（若有）逐项验证；确认 0x205 `state/flag/fault/token` 与 diagnostics 一致，wheel 停转。零速/E-stop 下 `motor_apply()` 输出 IN1=IN2=100% 为 8870 制动（短接绕组），不是 PWM=0 的 coast；若实测电机仍滑行，优先查驱动板 VREF/IN 接线与电池电压，而不是把 100% 改回 0。
7. 若需急停冻结云台/转向，再决定是否改协议（当前 0x103 与 RTT `steer` 不受 E-stop 限制）。

## 本次已固化位置

- 源码修复（RTOS 自检）：`stm32/self-prj/Core/Src/freertos.c`、`rtt_console.c`、`imu.c`、`main.c`、`stm32f4xx_it.c`（差异 `docs/workflow/evidence/2026-12-15/stm32-reliability-fixes.diff`）
- 源码修复（总供电四现象）：`imu.c`（阻塞读+BUSY 恢复）、`motor.c`（零速制动）、`servo.c`/`servo.h`（优先级 4、先写 CCR、中位标定值）、`oled.c`/`freertos.c`（1Hz 变化重绘 + 整帧单事务）、`ackermann.c`/`gimbal.c`（中位到最近限位的 us/deg）（差异 `docs/workflow/evidence/2026-12-15/stm32-blocking-imu-brake-servo-oled.diff`）
- 证据：`docs/workflow/evidence/2026-12-15/rtt-final-after-reliability-fixes.log`、`rtt-final-blocking-imu-oled-servo-fix.log`、`rtt-imu-blocking-first.log`、`rtt-oled-fullframe.log`、`rtt-console-missing-arg-test.txt`、`final-bus-after-reliability-fixes.txt`、`gateway-final-after-reliability-fixes.log`、`rtt-scope-ch1-after-fix.bin`
- 调试说明：`stm32/self-prj/README-debug.md`（构建/烧录/RTT/总供电前检查）

## 9. 运行时标定与启动舵机静音（CAN v5）

- **Flash 记录不要 packed**：自然布局 + `_Static_assert(sizeof(CalibRecord)==80)` + memcpy 读取，避免 `-Waddress-of-packed-member` 和未对齐访问；记录头带 magic/version/length/CRC32，启动失败回退默认值。
- **STM32F4 擦写被 RTOS 中断打断会 PGS/PGA**：实测 doubleword 编程时 HAL `ErrorCode=0x0A`、Sector 7 仍全 F；改为 32 位字编程并在每次 `HAL_FLASH_Program` 前后短暂 `__disable_irq()/__enable_irq()`（保存 PRIMASK），擦除阶段可保持中断。写后回读并复位 D-cache；SAVE 失败把阶段/索引/FLASH_SR/sector error 编入 0x206 value，方便无 RTT 时诊断。
- **标定校验不要强制跨字段一致**：默认表常卡在边界，要求 `max_deg*|us_per_deg|` 落在脉宽跨度内会让单改 `center_us` 被拒；逐字段标定（中位→斜率→限位）应允许中间态，输出始终限幅，按限幅后的实际脉宽反算角度。
- **会话结束必须显式回中**：`gimbal_center()` 在云台 disabled 时是 no-op；标定会话结束/恢复默认要直接写 pan/tilt 标定中位，不能依赖 `gimbal_center()`。raw 标志在退出时清掉，`servo_resume_outputs()` 保留当前脉宽而不是重置中位。
- **启动舵机延迟起振**：`servo_init()` 只配置并保持输出暂停，等 RTT/OLED/IMU 校准完成后再 `servo_start()`；启动 TIM13 前先写首帧 CCR=中位并清计数器/标志，避免上电首脉冲毛刺/电源未稳导致云台杂音。RTT 打印 muted/scan started 便于复验。
- **CAN 命令回复要抗邮箱满**：0x206 可能与 250 Hz 遥测争 TX 邮箱；回复直接发送失败时入小队列，由命令循环重试；Flash 擦写后把 RX FIFO 里的帧重新入环形缓冲，保住期间到达的 E-stop engage。
- **主机 override 与 defaults 的语义**：`defaults` 是显式恢复 MCU 默认值，必须清除 host override 标志，否则 resync 后的 SET 会把旧主机值写回；MCU 复位则保留 override 并在同步后重放。
- **rclpy Parameter 构造签名**：Jazzy 是 `Parameter(name, type_, value)`；`Parameter(name, value)` 会把 value 当 type 抛 TypeError。CLI 设置后延迟回读确认，不要只看 set 返回。
- **J-Link halt 会制造总线错误**：MCU 运行时 halt 会停掉 CAN ACK，板端 error-warn/pass 计数上升并偶发丢帧；验证协议时不要与 J-Link halt 并发，或把 halt 造成的丢帧与固件缺陷区分开。
- **已固化到**：`stm32/self-prj/Core/Src/calib.c`、`servo.c`、`gimbal.c`、`ackermann.c`、`encoder.c`、`can_protocol.c`、`main.c`、`rtt_console.c`；`app/src/robot_can_gateway/src/can_gateway_node.cpp`、`can_protocol.cpp`、`can_interface.cpp`、`kinematics.cpp`、`srv/CalibCommand.srv`；`tools/robot_calibration.py`；证据 `docs/workflow/evidence/2026-12-15/`。
