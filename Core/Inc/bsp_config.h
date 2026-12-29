#ifndef USER_BSP_CONFIG_H
#define USER_BSP_CONFIG_H

#define MAX_SYSTICK_TASK 32
#define UART_NUM 8  // 仅测距串口使用 UART_DRIVES，LPUART1 独立发送
#define UART_CALLBACK_NUM 8
#define STP23_NUM 8
#define STP23_CALLBACK_NUM 8
#define PRECISION_CIR 4  // 每度 4 个采样格
#define DISTOV 1000
#define TELEMETRY_PERIOD_MS 100U

#endif
