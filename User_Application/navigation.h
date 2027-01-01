#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "../../NaviCan.h"

#include "../User_Algorithm/user_distance_control.h"
#include "../User_Drives/User_Sensor/user_stp23.h"
#include "../User_Drives/User_Peripheral/user_uart.h"

extern UART_DRIVES user_stp_uart[STP23_NUM];
extern STP23_DRIVES user_stp23_num[STP23_NUM];
extern DistanceControl user_distance_control;
extern uint32_t navigation_tx_errors;

#define NV3_FRAME_SIZE 50U
#define NV4_FRAME_SIZE 84U
void NavigationCan_Extension(uint8_t *out,uint32_t now);
#define NV3_HEADING_VALID 0x01U
#define NV3_POSE_VALID    0x02U
#define NV3_YAW_VALID     0x04U
#define NV3_VELOCITY_VALID 0x08U

typedef struct {
    int32_t x_mm, y_mm;
    float heading_deg;
    uint32_t sample_ms;  // 底盘时钟，取自同一时刻的 0x202
} NavigationPose;

typedef struct {
    NaviHeading heading;
    NaviState state;     // 0x203 无采样时间戳，独立保留最新值
    NavigationPose pose;
    NaviGimbalYaw yaw;   // 0x206 编码器反馈，保持原始电机正方向
    NaviGimbalYaw pose_yaw;
    uint32_t heading_rx_ms, state_rx_ms, pose_rx_ms, yaw_rx_ms;  // H743 本机时钟
    uint8_t heading_valid, state_valid, state_yaw_valid, pose_valid, yaw_valid;
    uint8_t pose_yaw_valid;  // 0x206 与位姿时间戳一致
} NavigationCan;

extern NavigationCan navigation_can;
void NavigationCan_Init(void);
void NavigationCan_Poll(uint32_t now);

void Navigation_Init(void);

#endif
