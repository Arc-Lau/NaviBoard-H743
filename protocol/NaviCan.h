#ifndef NAVI_CAN_H
#define NAVI_CAN_H
#include <stdint.h>

// Classic CAN, 11-bit IDs, little-endian on all three STM32s.
#define CAN_REMOTE_CONTROL_ID    0x200U
#define CAN_CHASSIS_MOTION_ID    0x201U
#define CAN_GYROSCOPE_ID         0x202U
#define CAN_CHASSIS_CONDITION_ID 0x203U
#define CAN_NAVI_HEARTBEAT_ID    0x204U
#define CAN_CHASSIS_POSITION_ID  0x205U
#define CAN_GIMBAL_YAW_ID        0x206U
#define NAVI_YAW_UNAVAILABLE     0x7fc00000U  // 0x203 quiet NaN, velocities still valid
#define NAVI_POSITION_PERIOD_MS  10U
#define NAVI_COMMAND_TIMEOUT_MS  30U
#define NAVI_HEARTBEAT_PERIOD_MS 10U
#define NAVI_HEARTBEAT_TIMEOUT_MS 50U
#define NAVI_HEARTBEAT_MAGIC     0x33343748U  // "H743" on the wire

// Match the original raw CAN2 sign convention at the existing 1.2 m/s cap.
// Both the chassis and the H743 must use this direction before frame rotation.
static inline int16_t Navi_AxisMmps(int16_t axis) {
    return (int16_t)(-axis * 1200 / 660);
}

typedef struct {
    uint32_t magic;
    uint32_t uptime_ms;
} NaviHeartbeat;

typedef struct {
    int16_t spin, yaw, forward, right;  // Remote axes, -660..660
} NaviRemote;
typedef struct {
    int16_t spin, yaw_step, vy, vx;     // spin axis, 1/600 degree, mm/s, mm/s
} NaviMotion;
typedef struct {
    float heading_deg;                 // Chassis, positive CCW
    uint32_t sample_ms;                // Chassis clock
} NaviHeading;
typedef struct {
    int16_t vx_current, vy_current;     // mm/s
    float yaw_deg;                     // actual multi-turn encoder angle, or NAVI_YAW_UNAVAILABLE
} NaviState;

typedef struct {
    float yaw_deg;                     // same encoder sample as 0x203
    uint32_t sample_ms;                // same chassis tick as 0x202 and 0x205
} NaviGimbalYaw;

// 0x205: signed LE24 X/Y in mm, then low 16 bits of the matching 0x202 time.
static inline void Navi_PutI24(uint8_t *p, int32_t mm) {
    const uint32_t bits = (uint32_t)mm;
    p[0] = (uint8_t)bits;
    p[1] = (uint8_t)(bits >> 8);
    p[2] = (uint8_t)(bits >> 16);
}

static inline int32_t Navi_GetI24(const uint8_t *p) {
    const uint32_t bits = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    return (int32_t)(bits ^ 0x800000U) - 0x800000;
}

static inline int Navi_PackPosition(uint8_t data[8], int32_t x_mm, int32_t y_mm, uint32_t sample_ms) {
    if (x_mm < -8388608 || x_mm > 8388607 || y_mm < -8388608 || y_mm > 8388607) return 0;
    Navi_PutI24(data, x_mm);
    Navi_PutI24(data + 3, y_mm);
    data[6] = (uint8_t)sample_ms;
    data[7] = (uint8_t)(sample_ms >> 8);
    return 1;
}

_Static_assert(sizeof(NaviRemote) == 8 && sizeof(NaviMotion) == 8 &&
               sizeof(NaviHeading) == 8 && sizeof(NaviState) == 8 &&
               sizeof(NaviGimbalYaw) == 8 && sizeof(NaviHeartbeat) == 8, "CAN2 layout");
#endif
