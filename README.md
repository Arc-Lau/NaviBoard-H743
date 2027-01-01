# NaviBoard H743 导航固件

**AimuYcode 分支**使用 84 字节 NV4。接线、同步方式、状态位、测试和建图步骤见 [IMU 与编码器联调](AIMU.md)。下文 NV3 部分仅作为原字段布局和旧版本参考。

本工程使用上一级 [NaviCan.h](../NaviCan.h) 定义的底盘反馈协议。目标为 STM32H743XIH6、25 MHz 外部晶振、LDO 供电、480 MHz 系统时钟。烧录前请核对实际核心板型号、供电和晶振。CubeMX 工程为 `NaviBoard-H743.ioc`。

## 构建

在本目录使用 Arm GNU Toolchain、CMake 3.31 或更高版本和 Ninja。

```powershell
cmake -S . -B out/h743 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build out/h743 --parallel
```

输出为 `out/h743/NaviBoard-H743.hex` 及同名 ELF、BIN、MAP。BIN 的 Flash 起始地址为 `0x08000000`。调试构建可将目录换成 `out/debug` 并指定 `-DCMAKE_BUILD_TYPE=Debug`。CLion 重新加载 CMake 后选择 `NaviBoard-H743.elf` 目标。

## 接线与数据

各 STP23 的 TX 接下表对应的 RX。串口均为 921600 8N1，使用 3.3 V 逻辑并共地。以 L1 为 0°，俯视逆时针为正。

| 通道 | 角度 | H743 串口 | RX | RX DMA |
|---|---:|---|---|---|
| L1 | 0° | USART1 | PB15 | DMA2 Stream0 |
| L2 | 45° | USART2 | PA3 | DMA2 Stream2 |
| L3 | 90° | USART3 | PD9 | DMA2 Stream4 |
| L4 | 135° | UART4 | PI9 | DMA1 Stream0 |
| L5 | 180° | UART5 | PD2 | DMA1 Stream2 |
| L6 | 225° | USART6 | PG9 | DMA2 Stream6 |
| L7 | 270° | UART7 | PF6 | DMA1 Stream4 |
| L8 | 315° | UART8 | PE0 | DMA1 Stream6 |

### CAN2 接收底盘里程计

PB12（FDCAN2_RX）和 PB13（FDCAN2_TX）经 CAN 收发器接底盘 CAN2，经典 CAN，1 Mbps。H743 只接收下表中的标准数据帧，DLC 8，多字节字段小端。底盘每 2 ms 检查八个电机反馈，反馈齐全且有效时才发送。H743 不发运动指令或导航心跳。

| ID | 周期 | 字节 0–7 |
|---|---|---|
| `0x202` | 2 ms | 0–3 为 float 航向（±180°，逆时针为正），4–7 为 uint32 底盘采样时间（ms） |
| `0x203` | 2 ms | 0–1、2–3 为 int16 底盘系 vx、vy（mm/s），4–7 为 float Yaw 编码器多圈相对角（°），无反馈时为位模式 `0x7FC00000` |
| `0x205` | 10 ms | 0–2、3–5 为有符号 24 位补码 X、Y（mm），6–7 为同次 `0x202` 采样时间的低 16 位 |
| `0x206` | 10 ms | 0–3 为 float Yaw 编码器多圈相对角（°），4–7 为 uint32 同次底盘采样时间（ms） |

里程计以底盘初始位置和朝向为原点和坐标轴。X、Y 的编码范围为 −8388608 至 8388607 mm，越界时底盘停止发送位置。轮速积分会累积漂移。

- 调试时查看 `navigation_can.pose` 的 `x_mm`、`y_mm`、`heading_deg`、`sample_ms`。仅在 `pose_valid == 1` 时使用。H743 在 10 ms 内按低 16 位配对位置与航向，保留匹配航向的完整 32 位底盘时刻。两帧均可先到，缺帧时不借用其他时刻的航向。
- `navigation_can.heading` 和 `navigation_can.state` 分别保存最新航向与运动状态。`0x203` 无时间戳，不能保证与位姿同一时刻。各项超时使用 H743 本机接收时钟。航向、状态分别在 10 ms 后失效，位置在 30 ms 未更新或航向失效时失效。失效后保留旧数值，读取前检查对应的有效标志。
- `navigation_can.state.yaw_deg` 保存最新的 `0x203` 编码器角，先检查 `state_yaw_valid`。底盘用 GM6020 多圈计数乘以 360°/8192，保留驱动的 −10° 零偏和电机正方向。Yaw 未上线或反馈中断达到 20 ms 时，底盘停发 `0x206`，在 `0x203` 中标记角度无效，继续上传速度和轮组里程计。
- `navigation_can.yaw` 保存最新的 `0x206`。它和同周期 `0x203` 使用同一个编码器快照。`sample_ms` 是底盘读取反馈的解算时刻。收到 `0x203` 的角度无效标记或 30 ms 未更新时，`yaw_valid` 清零。只有位姿和 Yaw 均有效且完整的 32 位时间戳相等时，`pose_yaw_valid` 才为 1。

### H743 的 LPUART1 输出协议 NV3

PB6（LPUART1_TX）输出 3.3 V 串口信号，921600、8N1、无流控。每 5 ms 发送 50 字节，约 10 kB/s。字段小端，无换行。可接 USB-TTL 的 RXD 并共地，选择 HEX 接收。现有 ESP32 和 NaviStudio 尚未适配 NV3。

| 字节偏移 | 字段 | 编码 |
|---|---|---|
| 0–2 | 帧头和版本 | 固定 `4E 56 03` |
| 3 | 有效标志 | bit0 最新航向，bit1 位姿，bit2 与位姿同步的 Yaw，bit3 速度，其余为 0 |
| 4–19 | L1 至 L8 | 8 个 uint16，单位 mm，0 表示缺测 |
| 20–21 | 最新底盘航向 | int16，0.01°，取最新有效 `0x202` |
| 22–23 | 位姿对应的底盘航向 | int16，0.01°，与 X、Y 同时刻 |
| 24–27、28–31 | X、Y | 两个 int32，单位 mm |
| 32–35 | 位姿采样时刻 | uint32，底盘毫秒时钟，取自匹配的 `0x202` |
| 36–39 | Yaw 实测多圈相对角 | IEEE 754 float32，单位 °，取自时间戳匹配的 `0x206` |
| 40–41、42–43 | 最新 vx、vy | 两个 int16，底盘系 mm/s，取自 `0x203`，无时间戳 |
| 44–47 | 打包时刻 | uint32，H743 本机毫秒时钟 |
| 48–49 | CRC-16/CCITT-FALSE | 覆盖字节 0–47，多项式 0x1021，初值 0xFFFF，不反射，结果不异或，低字节在前 |

无效的 CAN 字段填零，读取时以标志位为准。计算云台地图朝向应使用偏移 22 的配对航向和偏移 36 的相对角，并应用安装标定。偏移 20 的航向用于最新点云。位姿以 100 Hz 更新，连续两帧可能携带同一个底盘时间戳。两板各自计时，不能直接相减。激光保留每路 12 个样本的平均值，零值参与平均，断流后保留最后一次读数。打包时刻不能视作八路激光的共同采样时刻。

以下为主机测试的完整输出示例。最新航向为 90°，位姿为 (−1234 mm, 5678 mm, −89.75°)，Yaw 为 −720.5°，速度为 (−800, 240) mm/s。

```text
4E 56 03 0F D2 04 00 00 00 00 00 00 00 00 00 00
00 00 E1 10 28 23 F1 DC 2E FB FF FF 2E 16 00 00
FA FF FF FF 00 20 34 C4 E0 FC F0 00 05 00 00 00
C7 E4
```

## 处理流程

- `Core/Src/main.c` 完成 HAL 和外设初始化后调用 `Navigation_Init()`。主循环执行 `LOOP_EVENT_Handle()`，依次分发串口回调和检查 LPUART1 发送周期。
- `User_Drives/User_Peripheral` 用循环 DMA 和空闲、半满、全满中断收数，环形缓冲区位于 AXI SRAM。默认没有开启 D-Cache。各 UART RX 启用内部上拉，避免空闲输入悬空。LPUART1 单独使用中断发送。若到下一个 5 ms 周期仍处于 BUSY_TX，记录一次发送错误，中止超时发送并尝试发送新帧。
- `User_Drives/User_Sensor` 使用原工程的 `STP23_Handle`。每次回调取最后一个以 `54 2C` 开头的完整 47 字节帧，按小端解码，不校验 CRC。观察 `user_stp23_num[i].raw_distance`、`.distance`、`user_stp_uart[i].rx_error_count`、`.rx_overflow_bytes` 和 `navigation_tx_errors`。驱动数组下标从 0 开始，模块 ID 为 1 至 8。
- `Stp_To_Circle` 按 `(id - 1) * 45` 计算安装角。原工程的 `delta_angle_fortest` 从 0.45° 开始，每毫秒增加 0.5°，达到 370° 后归零。它只影响板内 `Circle_Update`，NV3 始终按模块编号输出距离。历史角数组按 ID 直接索引，预留下标 0。
- `User_Algorithm/Src` 中的距离控制、滤波和坐标运算沿用同级 `NaviBoard` 源码。和原主循环一样，当前不主动调用 `Circle_Handle`。手动调用时需提供有效速度向量。原滤波按 360 点循环，原 `Circle_Update` 在整帧为零时存在除零风险。FDCAN1 仅保留硬件初始化。

## 主机回归测试

使用本机 GCC 构建模拟 HAL，测试范围截止到 H743 的 LPUART1 输出。

```powershell
$bin = (Split-Path (Get-Command gcc).Source).Replace('\','/')
cmake -S tests -B out/host -G Ninja -DCMAKE_C_COMPILER=gcc "-DCMAKE_C_FLAGS=-B$bin/ -pipe"
cmake --build out/host
ctest --test-dir out/host -V
```

测试覆盖八路串口与安装角、DMA 环回、拆包、连续帧、串口错误恢复、含零样本平均、毫米距离、断流保持、发送忙恢复、测试角、原始滤波、CAN2 启动失败、航向过滤、坐标编码、乱序配对、时间回绕、Yaw 断线与恢复、NV3 字段和 CRC 校验。实板仍需验证时钟、引脚、传感器输入和无线通信。
