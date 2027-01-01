#include "bsp.h"
#include <string.h>

extern UART_HandleTypeDef huart1, huart2, huart3, huart4;
extern UART_HandleTypeDef huart5, huart6, huart7, huart8, hlpuart1;

UART_DRIVES user_stp_uart[STP23_NUM];
STP23_DRIVES user_stp23_num[STP23_NUM];
DistanceControl user_distance_control;
uint32_t navigation_tx_errors;
static uint32_t last_report_ms;

static void put16(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *p, uint32_t value) {
    put16(p, (uint16_t)value);
    put16(p + 2, (uint16_t)(value >> 16));
}

static int16_t Centidegrees(float deg) {
    return (int16_t)(deg * 100.0f + (deg < 0 ? -0.5f : 0.5f));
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
    NavigationCan_Poll(now);
    if (now - last_report_ms < TELEMETRY_PERIOD_MS) return;
    last_report_ms = now;

    // NV4 retains the NV3 payload, followed by independent IMU telemetry.
    static uint8_t frame[NV4_FRAME_SIZE] = {'N', 'V', 4};
    _Static_assert(STP23_NUM == 8, "NV4 requires eight lasers");
    if (hlpuart1.gState != HAL_UART_STATE_READY) {
        // 84 字节正常约 912 us 发完。到下一个 5 ms 周期仍忙，丢弃旧帧并恢复 TX。
        ++navigation_tx_errors;
        if (hlpuart1.gState != HAL_UART_STATE_BUSY_TX ||
            HAL_UART_AbortTransmit(&hlpuart1) != HAL_OK) return;
    }
    const NavigationCan *c = &navigation_can;
    frame[3] = (c->heading_valid ? NV3_HEADING_VALID : 0U) |
               (c->pose_valid ? NV3_POSE_VALID : 0U) |
               (c->pose_yaw_valid ? NV3_YAW_VALID : 0U) |
               (c->state_valid ? NV3_VELOCITY_VALID : 0U);
    for (unsigned i = 0; i < STP23_NUM; ++i)
        put16(frame + 4 + 2 * i, (uint16_t)(user_stp23_num[i].distance + 0.5f));
    // 点云保留最新航向。云台朝向使用与 XY 同一底盘时刻的航向和相对角。
    put16(frame + 20, c->heading_valid ? Centidegrees(c->heading.heading_deg) : 0);
    put16(frame + 22, c->pose_valid ? Centidegrees(c->pose.heading_deg) : 0);
    put32(frame + 24, c->pose_valid ? (uint32_t)c->pose.x_mm : 0);
    put32(frame + 28, c->pose_valid ? (uint32_t)c->pose.y_mm : 0);
    put32(frame + 32, c->pose_valid ? c->pose.sample_ms : 0);
    uint32_t yaw_bits = 0;
    if (c->pose_yaw_valid) memcpy(&yaw_bits, &c->pose_yaw.yaw_deg, sizeof yaw_bits);
    put32(frame + 36, yaw_bits);
    put16(frame + 40, c->state_valid ? c->state.vx_current : 0);
    put16(frame + 42, c->state_valid ? c->state.vy_current : 0);
    put32(frame + 44, now);
    NavigationCan_Extension(frame+48,now);
    put16(frame + 82, crc16(frame, 82));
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
    NavigationCan_Init();
}
