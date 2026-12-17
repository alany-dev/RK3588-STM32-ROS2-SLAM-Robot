# 2026-12-17 E-stop 只锁驱动电机，云台/转向保持可控（CAN v6）

> 决策：`docs/workflow/decisions.md` `D-2026-12-17-05`。

## 结论

用户 2026-12-17 明确：**E-stop 期间云台/转向允许转动，驱动电机仍需停止**。已按此实现
固件与网关，并在本机/板端完成构建与协议测试；**未烧录到实车，未在实车 E-stop 状态
执行转向或云台动作**。

- 协议：v5 → v6，向后兼容；新增 `0x106 SteerCmd`（host → MCU，DLC 4）。
- 固件：E-stop 只调用 `ackermann_stop_drive()`（轮速/v/ω 归零，保留转向脉宽）；E-stop
  锁存路径不再回中。`0x103` 云台在 E-stop 期间继续接受；`0x106` 仅在 E-stop 且非标定
  会话时执行。**解除后**网关仍以 100 Hz 发送零 `0x101`，固件按既有零速逻辑
  `ackermann_set_cmd(0,0)` 回正转向；该回正不是 E-stop 锁存路径触发的。
- 网关：`/steer_cmd`（`std_msgs/Float32`，度）仅在 E-stop 激活时接受，以 20 Hz 发
  `0x106`；E-stop 触发/解除清空转向目标缓存；非 E-stop 拒绝该 topic。`/cmd_vel` 在
  E-stop 期间仍被拒绝；`0x101` 在固件 E-stop 期间仍被忽略。
- 云台：现有 `/gimbal_cmd` → `0x103` 路径未改，E-stop 期间继续以 20 Hz 保活。

## 帧与状态

`0x106` 布局（小端）：

| 字节 | 内容 |
|---|---|
| 0..1 | `int16 steer_deg_x100`，单位 0.01°，解析范围 ±90° |
| 2 | `uint8 sequence` |
| 3 | `uint8 flags`，bit0 = valid（`0x01`） |

固件执行条件：

1. DLC = 4，flags 只允许 valid 位且必须置位；
2. `g_estop_active != 0`；
3. `!calib_session_active()`；
4. 角度在 ±90° 内，且该流序号为新的；
5. `ackermann_set_steer(deg * pi/180)` 按标定表 `min_deg..max_deg` 与
   `min_us..max_us` 限幅。

因为 E-stop 已把 `v_mms` 置 0，`ackermann_set_steer()` 只更新转向舵机脉宽，不会给
驱动轮目标速度；驱动电机仍由 `motor_control_latch_estop()` 锁存制动。

网关行为：

- E-stop 判定：`estop_active_`（ROS 请求）或 `mcu_estop_active_`（0x205 状态）或
  `estop_release_pending_`。
- 只有 E-stop 激活且收到过 `/steer_cmd` 才发送 `0x106`，发送频率 20 Hz。
- E-stop engage/release 清空 `steer_cmd_seen_`；下一次 E-stop 不会自动套用旧角度。
- `/joint_states` 在 E-stop 转向时发布缓存角度，便于 TF/URDF 消费者观察。
- `/steer_cmd` 非有限值、超出标定 `steer.min_deg..steer.max_deg` 时拒绝并保留上次目标。

## 改动位置

- `stm32/self-prj/Core/Inc/can_protocol.h`：协议 v6、`CAN_ID_STEER_CMD 0x106`、DLC。
- `stm32/self-prj/Core/Inc/ackermann.h`、`Core/Src/ackermann.c`：`ackermann_stop_drive()`。
- `stm32/self-prj/Core/Src/can_protocol.c`：RX 过滤加入 `0x106`；E-stop engage/release
  改用 `ackermann_stop_drive()`；E-stop 期间 0x101 超时只停驱动；新增 `0x106` 分发。
- `app/src/robot_can_gateway/include/robot_can_gateway/can_protocol.hpp`、
  `src/can_protocol.cpp`：v6 常量、`SteerCommand` 与 `encode_steer_command()`。
- `app/src/robot_can_gateway/include/robot_can_gateway/can_gateway_node.hpp`、
  `src/can_gateway_node.cpp`：`/steer_cmd` 订阅、`send_steer_target()`、20 Hz 发送、
  E-stop 缓存清理、`/joint_states`。
- `app/src/robot_can_gateway/test/test_can_protocol.cpp`：`0x106` 编码与 DLC 断言。

## 已执行验证

### 1. STM32 固件 clean build（VMware，arm-none-eabi-gcc）

```text
cmake --build --preset Debug --clean-first
[83/83] Linking C executable self-prj.elf
RAM:   38472 B / 128 KB (29.35%)
CCMRAM: 0 B / 64 KB (0.00%)
FLASH: 132804 B / 512 KB (25.33%)
text=132132 data=616 bss=37856 dec=170604
```

日志：`firmware-build-estop-steer.log`。构建只证明代码/链接正确，不证明实机行为。

### 2. 板端 `robot_can_gateway` 构建与功能测试（Jazzy/aarch64）

在 `/home/cat/work/robot-can-gateway` 同步本包后：

```text
Finished <<< robot_can_gateway [45.8s]
1/2 Test #1: can_protocol ............... Passed
2/2 Test #2: motion_test_lease .......... Passed
100% tests passed, 0 tests failed out of 2
```

同时 `/home/cat/work/robot-jazzy` 全工作区构建包含本包（9 包通过），见
`board-colcon-build-full.log`。

说明：该工作区的 8 项 CTest 中 2 项功能测试通过；copyright/cpplint/lint_cmake/
uncrustify/xmllint 失败是仓库既有的缺少版权头、tab 缩进等风格问题，与本次功能改动
无关，本轮未批量改写风格。见 `board-tests.log`。

### 3. vcan 回环（仅验证 ROS → 网关 → CAN 帧编码，无硬件）

在板端创建 `vcan_test`（不影响真实 `can0`），以 `can_interface:=vcan_test` 启动网关，
用 `ros2 topic pub` 依次发送 `/steer_cmd` 10.0°（2 s）和 40.0°（2 s）：

- `candump` 捕获 **86 帧 `0x106`**，数据 `E8 03 xx 01`（10.00°、递增序号、valid）；
- 未出现 `A0 0F`（40.00°）帧；网关日志
  `Rejecting invalid /steer_cmd; retaining last safe E-stop target`；
- 网关同时按 E-stop 状态发送 `0x101` 零速与 `0x102` engage 保活。

证据：`vcan-steer-candump.log`、`vcan-steer-gateway.log`、`vcan-steer-pub.log`。该测试
只证明网关接受/拒绝与帧编码，不证明固件执行、舵机动作或车轮保持停止。

### 4. 尚未执行（需要用户按安全门完成）

- 烧录 `stm32/self-prj/build/Debug/self-prj.elf` 到 STM32。
- 架空/断驱动动力条件下验证：
  1. E-stop 激活时 `/cmd_vel` 仍被拒绝，`0x101` 不驱动车轮；
  2. `/steer_cmd` 在 E-stop 下改变前轮角度（±10° 小步进），解除后 `/steer_cmd` 被拒绝；
  3. `/gimbal_cmd` 在 E-stop 下仍可改变云台；
  4. E-stop 解除后驱动轮仍保持停止，直到新的合法 `/cmd_vel`；
  5. 实体急停可立即切断动力，且与 CAN E-stop 状态一致。
- 不要在总供电、车轮着地、人员靠近时执行转向/云台测试。E-stop 是唯一物理停止；
  ROS 网关的软件限制不是硬件截止。

## 未决/风险

- 实车 E-stop 期间转向/云台的电源与机械保持尚未复验；若转向舵机在 E-stop 时失电，
  需按实际供电拓扑确认其是否仍可转动。
- `0x106` 采用“E-stop 下保持目标”的语义；网关掉线后 MCU 保持最后脉宽，不自动回中。
- E-stop 解除后零速 `0x101` 会回正转向；若需要解除后保持 E-stop 期间设定的角度，需要
  另行设计/确认保持语义，当前未实现。
- 非 E-stop 时 `/steer_cmd` 被拒绝，行驶中的转向仍只由 `0x101` 的阿克曼运动学决定。
- 未把 `0x106` 加入 `0x205` 遥测；转向角度仍由网关缓存与 `/joint_states` 表达，未从
  MCU 回读实际舵机脉宽。
