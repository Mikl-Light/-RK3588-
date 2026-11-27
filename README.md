# 轮式巡检机器人：STM32F4 底盘固件 + RK3588 上位机

## Bootloader —— OTA升级固件

## Core —— 底盘固件

## warehouse_inspector —— 上位机代码

## 串口协议（460800, 8N1, ASCII）

上位机 → 底盘

- `V,<vx>,<vy>,<wz>\r` 速度指令，m/s、m/s、rad/s
- `TELEM,ON` / `TELEM,OFF` / `TELEM,<ms>` / `TELEM,NOW` / `TELEM,BIN` / `TELEM,ASCII`
- `$ACK,<seq>\r` 心跳应答
- `HB` / `HB,ON` / `HB,OFF` 心跳 failsafe 查询与开关

底盘 → 上位机

- `$HB,<seq>\r\n` 每 200ms 无条件发送
- `$T,...\r\n` 遥测（ASCII，31 个字段，50Hz）
- `0xAA 0x55 0x02 ...` 遥测（二进制，112 字节，含 CRC-8）
- `OK ...\r\n` / `ERR ...\r\n` 命令应答

## 已知问题

### 1. 心跳 failsafe 未闭环（P0，安全相关）

固件侧设计完整，`Core/Src/chassis.c`：

- 每 200ms 发 `$HB,<seq>`，与遥测开关、帧格式无关
- 收到第一帧 `$ACK,<seq>` 才置 `ack_ever_rx`（武装），之前不判超时
- 武装后 600ms 收不到 ACK → `link_lost` 锁存 + 全轮停车，此后 `V` 指令回 `ERR LINK LOST`
- `HB,OFF` 是逃生门，关闭判定并解除锁存

上位机侧缺失：`warehouse_inspector/warehouse_inspector/chassis_bridge.py` 只发送 `V,...` 与 `TELEM ON`，从不发送 `$ACK`。因此 `ack_ever_rx` 恒为 `false`，600ms 超时判定一次都不会执行，这套安全保护目前实际不生效。

需要做三件事：

1. 桥在 `_rx_loop` 收到 `$HB,<seq>` 时回一行 `$ACK,<seq>`
2. 固件 `HB` 查询的输出补一位「是否已武装」，现在只报 `FAILSAFE ON/OFF` 与 `LINK OK/LOST`，恰好把 `ack_ever_rx` 藏起来了
3. `HB,ON` 时一并重置 `ack_last_rx_ms`，否则关闭一段时间后再打开，下一拍就判超时、当场自停

### 2. 上位机只支持 ASCII 遥测

`chassis_bridge.py` 仅识别 `$T,` 开头的文本帧，且只解析前 24 个字段，`diag.flags` 等 7 个诊断字段被丢弃。二进制帧（`0xAA 0x55 0x02`，112 字节，带 CRC-8）收到即被静默丢弃，没有同步字搜索、长度校验与 CRC 校验。

副作用：固件若处于 `TELEM,BIN` 模式，桥会判定 `$T` 断流并每 2 秒补发 `TELEM ON`，日志表现为假故障。

### 3. ASCII 帧缺少完整性校验

`$T` 帧无 CRC，仅靠「字段数 ≥ 25」与整数转换失败做弱校验。而 `Core/Src/uart_io.c` 的发送环形缓冲满时会丢弃字节，被截断的 ASCII 帧仍可能通过弱校验，产生错位的位姿数据。二进制帧有 CRC-8（多项式 0x07，初值 0x00，覆盖 type 至 cov_yaw 共 109 字节），可拦截此类错误。

## 备注

协议与字段细节见 `Core/Src/telemetry.c`、`Core/Inc/telemetry.h` 以及 `chassis_bridge.py` 的解析分支。
