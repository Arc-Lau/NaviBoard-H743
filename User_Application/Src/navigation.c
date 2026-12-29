#include "bsp.h"
#include "../../../NaviCan.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan2;
extern UART_HandleTypeDef huart1, huart2, huart3, huart4;
extern UART_HandleTypeDef huart5, huart6, huart7, huart8, hlpuart1;

UART_DRIVES user_stp_uart[STP23_NUM];
STP23_DRIVES user_stp23_num[STP23_NUM];
DistanceControl user_distance_control;
uint32_t navigation_tx_errors;
static uint32_t last_report_ms;

static uint8_t can_ready, heading_valid;
static uint32_t heading_rx_ms;
static int16_t heading_cdeg;

static void Heading_Init(void) {
    // 经典 CAN2，1 Mbps，仅接收底盘的 0x202，不发送心跳或运动指令。
    const FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0,
        .FilterType = FDCAN_FILTER_MASK, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = CAN_GYROSCOPE_ID, .FilterID2 = 0x7ff
    };
    can_ready = hfdcan2.State == HAL_FDCAN_STATE_READY &&
        HAL_FDCAN_ConfigFilter(&hfdcan2, &filter) == HAL_OK &&
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
        HAL_FDCAN_Start(&hfdcan2) == HAL_OK;
}

static void Heading_Poll(uint32_t now) {
    // 只读已到达的帧，不等待 CAN。用本机时钟判断超时。
    if (now - heading_rx_ms >= 10U) heading_valid = 0;
    if (!can_ready) return;
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0);
    while (count--) {
        FDCAN_RxHeaderTypeDef h;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &h, data) != HAL_OK) break;
        if (h.Identifier != CAN_GYROSCOPE_ID || h.IdType != FDCAN_STANDARD_ID ||
            h.RxFrameType != FDCAN_DATA_FRAME || h.FDFormat != FDCAN_CLASSIC_CAN ||
            h.DataLength != FDCAN_DLC_BYTES_8) continue;
        NaviHeading sample;
        memcpy(&sample, data, sizeof sample);
        // 直接检查浮点位模式，-Ofast 下也能排除 NaN、无穷大和超出 ±180° 的值。
        uint32_t bits;
        memcpy(&bits, &sample.heading_deg, sizeof bits);
        if ((bits & 0x7fffffffU) > 0x43340000U) continue;
        float deg = sample.heading_deg;
        heading_cdeg = (int16_t)(deg * 100.0f + (deg < 0 ? -0.5f : 0.5f));
        heading_rx_ms = now;
        heading_valid = 1;
    }
}

static void put16(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint16_t crc16(const uint8_t *data, unsigned size) {
    uint16_t crc = 0xffff;
    while (size--) {
        crc ^= (uint16_t)*data++ << 8;
        for (unsigned i = 0; i < 8; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

// 原 NaviBoard 的 SysTick 测试角只用于板内 Circle_Update。
static void Navigation_TestAngleTick(void *arg) {
    (void)arg;
    delta_angle_fortest += 0.5f;
    if (delta_angle_fortest >= 370.0f) {
        delta_angle_fortest = 0.0f;
    }
}

static void Navigation_Handle(void) {
    const uint32_t now = HAL_GetTick();
    Heading_Poll(now);
    if (now - last_report_ms < TELEMETRY_PERIOD_MS) return;
    last_report_ms = now;

    // NV2 小端短帧。发送完成前不可修改缓冲区。
    static uint8_t frame[24] = {'N', 'V', 2};
    _Static_assert(STP23_NUM == 8, "NV2 requires eight lasers");
    if (hlpuart1.gState != HAL_UART_STATE_READY) {
        // 24 字节正常约 260 us 发完。到下一个 100 ms 周期仍忙，丢弃旧帧并恢复 TX。
        ++navigation_tx_errors;
        if (hlpuart1.gState != HAL_UART_STATE_BUSY_TX ||
            HAL_UART_AbortTransmit(&hlpuart1) != HAL_OK) return;
    }
    frame[3] = heading_valid;
    for (unsigned i = 0; i < STP23_NUM; ++i)
        put16(frame + 4 + 2 * i, (uint16_t)(user_stp23_num[i].distance + 0.5f));
    put16(frame + 20, heading_valid ? (uint16_t)heading_cdeg : 0);
    put16(frame + 22, crc16(frame, 22));
    if (HAL_UART_Transmit_IT(&hlpuart1, frame, sizeof frame) != HAL_OK)
        ++navigation_tx_errors;
}

void Navigation_Init(void) {
    // 数组下标 0..7 对应模块 1..8，安装角 0°..315°。
    UART_HandleTypeDef *const ports[] = {
        &huart1, &huart2, &huart3, &huart4, &huart5, &huart6, &huart7, &huart8
    };
    _Static_assert(STP23_NUM == sizeof ports / sizeof ports[0], "One STP23 per UART");
    for (unsigned i = 0; i < STP23_NUM; ++i) {
        UART_Init(&user_stp_uart[i], ports[i]);
        STP23_Init(&user_stp23_num[i], &user_stp_uart[i], i + 1);
    }
    static SysTick_Task test_angle;
    SysTick_InitTask(&test_angle, NULL, 1, 1, Task_REPEAT, Navigation_TestAngleTick);
    SysTick_StartTask(&test_angle);
    last_report_ms = HAL_GetTick();
    if (loop_event_num >= MAX_LOOP_EVENT) Error_Handler();
    loop_event[loop_event_num++] = Navigation_Handle;
    Heading_Init();
}
