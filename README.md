# NaviBoard H743 导航固件

本工程使用上一级 [NaviCan.h](../NaviCan.h) 定义的底盘航向。目标为 STM32H743XIH6、25 MHz 外部晶振、LDO 供电、480 MHz 系统时钟。烧录前请核对实际核心板型号、供电和晶振。CubeMX 工程为 `NaviBoard-H743.ioc`。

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

### CAN2 接收底盘航向

PB12（FDCAN2_RX）和 PB13（FDCAN2_TX）经 CAN 收发器接底盘 CAN2，经典 CAN，1 Mbps。H743 仅接收标准数据帧 `0x202`，DLC 8。字节 0–3 是小端 float 航向（±180°，逆时针为正），字节 4–7 是小端 uint32 底盘采样毫秒数。底盘每 2 ms 检查八个电机反馈，反馈齐全且有效时才发送航向。H743 使用本机接收时间判断超时，不发运动指令或导航心跳，不进行避障。

### H743 到 ESP32 的 NV2 短帧

**PB6（LPUART1_TX）接 ESP32-S3 GPIO18（UART1 RX）**，两板共地。921600、8N1、无流控。每 100 ms 发送 24 字节，约 240 B/s。多字节字段小端，无换行。

| 字节偏移 | 字段 | 编码 |
|---|---|---|
| 0–2 | 帧头和版本 | 固定 `4E 56 02` |
| 3 | 航向有效标志 | `01` 有效，`00` 缺失或超时 |
| 4–19 | L1 至 L8 | 依次 8 个 uint16，单位 mm，0 表示缺测 |
| 20–21 | 底盘航向 | int16 补码，0.01°，范围 −18000 至 18000 |
| 22–23 | CRC-16/CCITT-FALSE | 覆盖字节 0–21，多项式 0x1021，初值 0xFFFF，不反射，结果不异或，低字节在前 |

航向缺失或距上次有效接收达到 10 ms 时，标志和角度置零，继续发送。有效 0° 的标志为 `01`。例帧中 L1 至 L8 为 105、205、305、405、505、605、705、805 mm，航向为 −89.75°。

```text
4E 56 02 01 69 00 CD 00 31 01 95 01 F9 01 5D 02 C1 02 25 03 F1 DC 2D 47
```

沿用原测距算法，每路一帧 12 个读数求平均，零值也参与。打包时四舍五入到整数毫米。上电未收到测距时为 0，断流后保留最后一次读数。串口助手直连时 PB6 接 3.3 V USB-TTL 的 RXD 并共地，选择 HEX 接收。没有底盘和激光时也应每 100 ms 收到 `4E 56 02`、19 个 `00` 和 `17 4A`。旧版 8 字节曲线和 NV1 点云串口无法直接解码 NV2。

1. 电脑和 ESP32 连入同一手机热点，在 NaviStudio 启动 TCP 服务端，端口为 9027。确认 EspBoard 的目标地址和电脑当前 IP 一致。
2. 使用配套的 [EspBoard](../EspBoard/EspBoard/EspBoard.ino) 固件。在 Arduino 串口监视器选择 115200，发送 `L` 切到 LIVE。发送 `T` 会改为显示测试圆。
3. ESP32 校验后通过 TCP 原样转发 24 字节 NV2。NaviStudio 用有符号航向加模块安装角确定方向，航向失效时显示“无效”并使用车体系。连接正常时每秒 `nv2` 和 `tcp` 分别增加约 10。

## 处理流程

- `Core/Src/main.c` 完成 HAL 和外设初始化后调用 `Navigation_Init()`。主循环执行 `LOOP_EVENT_Handle()`，依次分发串口回调和检查 LPUART1 发送周期。
- `User_Drives/User_Peripheral` 用循环 DMA 和空闲、半满、全满中断收数，环形缓冲区位于 AXI SRAM。默认没有开启 D-Cache。各 UART RX 启用内部上拉，避免空闲输入悬空。LPUART1 单独使用中断发送。若到下一个 100 ms 周期仍处于 BUSY_TX，记录一次发送错误，中止超时发送并尝试发送新帧。
- `User_Drives/User_Sensor` 使用原工程的 `STP23_Handle`。每次回调取最后一个以 `54 2C` 开头的完整 47 字节帧，按小端解码，不校验 CRC。观察 `user_stp23_num[i].raw_distance`、`.distance`、`user_stp_uart[i].rx_error_count`、`.rx_overflow_bytes` 和 `navigation_tx_errors`。驱动数组下标从 0 开始，模块 ID 为 1 至 8。
- `Stp_To_Circle` 按 `(id - 1) * 45` 计算安装角。原工程的 `delta_angle_fortest` 从 0.45° 开始，每毫秒增加 0.5°，达到 370° 后归零。它只影响板内 `Circle_Update`，ESP32 始终按模块编号收到距离。历史角数组按 ID 直接索引，预留下标 0。
- `User_Algorithm/Src` 中的距离控制、滤波和坐标运算沿用同级 `NaviBoard` 源码。和原主循环一样，当前不主动调用 `Circle_Handle`。手动调用时需提供有效速度向量。原滤波按 360 点循环，原 `Circle_Update` 在整帧为零时存在除零风险。FDCAN1 仅保留硬件初始化。

## 主机回归测试

使用本机 GCC / G++，在独立目录构建模拟 HAL。存在同级 EspBoard 工程时，测试还会直接编译 ESP32 接收器及发送队列，逐字节验证 NV2 转发结果，输出 `nv2-test.bin`。

```powershell
$bin = (Split-Path (Get-Command gcc).Source).Replace('\','/')
cmake -S tests -B out/host -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ "-DCMAKE_C_FLAGS=-B$bin/ -pipe" "-DCMAKE_CXX_FLAGS=-B$bin/ -pipe"
cmake --build out/host
ctest --test-dir out/host -V
```

测试覆盖八路串口与安装角、DMA 环回、拆包、连续帧、串口错误恢复、含零样本平均、毫米距离、断流保持、发送忙恢复、测试角、原始滤波、CAN2 启动失败、航向过滤、超时恢复及短帧校验。实板仍需验证时钟、引脚、传感器输入和无线通信。
