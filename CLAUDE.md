# NaviBoard-H743 工程维护

工程以 STM32H743XIH6 为目标，使用 C11、STM32H7 HAL 和裸机事件循环。构建、测试、引脚及串口协议见 [README.md](README.md)。

- 外设配置源为 `NaviBoard-H743.ioc`。CubeMX 生成文件中的应用入口放在 USER CODE 区间内。重新生成后核对八路 RX 循环 DMA、工程源目录、时钟和链接脚本。
- `User_Architect` 包含 SysTick 调度、编解码和缓冲队列。`User_Drives` 管理 UART 及 STP23。`User_Algorithm` 使用毫米和度。`User_Application/Src/navigation.c` 管理通道映射、事件注册和遥测周期。
- 导航算法、STP23 解码和测试角逻辑沿用同级 `NaviBoard`。SysTick 更新测试角，主循环分发测距回调并调度发送，当前未调用 `Circle_Handle`。DMA1/2 的缓冲区放在 AXI SRAM。若以后开启 D-Cache，需要同步核对缓存一致性。
- LPUART1 发往 ESP32 的数据使用独立缓冲区。调试日志可用 SEGGER RTT，保持数据串口纯净。
- FDCAN 仅保留初始化。普通串口 1 至 8 对应 L1 至 L8，安装角从 0° 到 315°，间隔 45°。LPUART1 每 100 ms 只发送按编号排列的 8 个单字节厘米值。
