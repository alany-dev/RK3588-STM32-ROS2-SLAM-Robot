# mcp251x 驱动补丁（6.1.172 板端实测）

本目录保存 LubanCat-5 板端 CAN 闭环调试中验证过的 `mcp251x` 驱动源码变体，基于上游 Linux 6.1.172 的 `drivers/net/can/spi/mcp251x.c`（Archived LubanCat SDK 6.1.99 源码），并针对板端实测故障做了最小修改。

## 修改内容

1. **DT IRQ 电平触发**：配套 `targets/lubancat-5/overlays/mcp2515-spi0-m1-level-irq-overlay.dts` 把 `interrupts` 从 `<14 2>`（edge falling）改为 `<14 8>`（level-low），匹配 MCP2515 低有效 INT 引脚；板端 `/proc/interrupts` 可见 `rockchip_gpio_irq 14 Level spi0.0`。
2. **TX 看门狗**：100ms `delayed_work` 检查 `tx_busy`；超过 500ms 未完成时读取 `CANINTF/CANSTAT/CANCTRL`。若芯片脱离 normal 模式（实测现场 `CANSTAT=0x80`、`CANCTRL=0x87`，MCP2515 被复位回 CONFIG 模式），执行 `mcp251x_hw_reset()` + `mcp251x_setup()` + `mcp251x_set_normal_mode()` 并清除 `tx_busy`、唤醒队列；日志输出 `chip left normal mode ...` 与 `tx_busy stuck ... recovered`。
3. **debugfs 寄存器只读转储**：`/sys/kernel/debug/mcp251x/regs` 输出 CANSTAT/CANCTRL/CANINTF/CANINTE/EFLG/TEC/REC/TXB0-2CTRL 与 `tx_busy` 状态，便于现场诊断（需要 debugfs 挂载与 root）。

## 板端构建（6.1.172 headers）

```bash
make -C /lib/modules/6.1.172/build M=$PWD modules
```

生成的 `mcp251x.ko` vermagic 为 `6.1.172 SMP mod_unload modversions aarch64`，与原模块一致。

## 替换与回退

```bash
ORIG=/lib/modules/6.1.172/kernel/drivers/net/can/spi/mcp251x.ko
sudo cp -a "$ORIG" "$ORIG.bak-orig"
sudo ip link set can0 down
sudo rmmod mcp251x
sudo cp mcp251x.ko "$ORIG"
sudo depmod -a 6.1.172
sudo insmod "$ORIG"
sudo ip link set can0 type can bitrate 500000 restart-ms 100
sudo ip link set can0 up
```

回退：把 `mcp251x.ko.bak-orig` 覆盖回原路径、`depmod -a 6.1.172` 后重新加载。

## 实测结果

- 遥测 0x201/202/203/204/205 稳定（0x205 固定 1Hz，需 0x205 发送重试修复配合）。
- E-stop 握手成功：0x205 `estop_state=0x02 (RELEASED)`、token 匹配。
- 零速 `/cmd_vel` 经 gateway 发 0x101 正常。
- 看门狗捕获到一次 `chip left normal mode (stat=0x80 ctrl=0x87), reinitializing`，随后链路自动恢复。
- 仍偶发瞬时 `ENOBUFS`（can0 `tx_queue_len=10` 满队列，未再造成链路失效）。
