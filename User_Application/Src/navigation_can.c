#include "bsp.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan2;
NavigationCan navigation_can;
#include "aimu_sync.h"
void NavigationCan_Extension(uint8_t *out,uint32_t now){ AimuPack(out,now); }
static struct {NaviGimbalYaw value;uint32_t rx;uint8_t valid;} encoders[8];

#define FEEDBACK_TIMEOUT_MS 10U
#define POSE_TIMEOUT_MS (3U * NAVI_POSITION_PERIOD_MS)
#define HISTORY_SIZE 8U  // 500 Hz 航向，覆盖 10 ms 的配对窗口

static uint8_t can_ready;
static struct {
    NaviHeading sample;
    uint32_t rx_ms;
    uint8_t valid;
} history[HISTORY_SIZE];
static unsigned next_heading;
static struct {
    int32_t x_mm, y_mm;
    uint16_t stamp;
    uint32_t rx_ms;
    uint8_t valid;
} position;

void NavigationCan_Init(void) {
    // 只接收底盘反馈，不发运动指令或导航心跳。
    const FDCAN_FilterTypeDef feedback = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0,
        .FilterType = FDCAN_FILTER_DUAL, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = CAN_GYROSCOPE_ID, .FilterID2 = CAN_CHASSIS_CONDITION_ID
    };
    const FDCAN_FilterTypeDef odometry = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 1,
        .FilterType = FDCAN_FILTER_DUAL, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = CAN_CHASSIS_POSITION_ID, .FilterID2 = CAN_GIMBAL_YAW_ID
    };
    const FDCAN_FilterTypeDef imu = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 2,
        .FilterType = FDCAN_FILTER_DUAL, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = 0x207, .FilterID2 = 0x208
    };
    can_ready = hfdcan2.State == HAL_FDCAN_STATE_READY &&
        HAL_FDCAN_ConfigFilter(&hfdcan2, &feedback) == HAL_OK &&
        HAL_FDCAN_ConfigFilter(&hfdcan2, &odometry) == HAL_OK &&
        HAL_FDCAN_ConfigFilter(&hfdcan2, &imu) == HAL_OK &&
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
        HAL_FDCAN_Start(&hfdcan2) == HAL_OK;
}

static void MatchPose(void) {
    if (!position.valid) return;
    for (unsigned i = 0; i < HISTORY_SIZE; ++i) {
        const NaviHeading *h = &history[i].sample;
        if (!history[i].valid || (uint16_t)h->sample_ms != position.stamp) continue;
        position.valid = 0;
        // 无符号差值兼容底盘毫秒计数回绕。重复或迟到的旧位姿不刷新有效期。
        const uint32_t delta = h->sample_ms - navigation_can.pose.sample_ms;
        if (navigation_can.pose_valid && (!delta || delta >= 0x80000000U)) return;
        navigation_can.pose = (NavigationPose){
            position.x_mm, position.y_mm, h->heading_deg, h->sample_ms
        };
        navigation_can.pose_rx_ms = position.rx_ms;
        navigation_can.pose_valid = 1;
        return;
    }
}

// 直接检查浮点位模式，-Ofast 下也能过滤 NaN 和无穷大。
static uint32_t MagnitudeBits(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits & 0x7fffffffU;
}

static void Receive(uint32_t id, const uint8_t data[8], uint32_t now) {
    if (id == CAN_GYROSCOPE_ID) {
        NaviHeading h;
        memcpy(&h, data, sizeof h);
        if (MagnitudeBits(h.heading_deg) > 0x43340000U) return;  // ±180°
        AimuReceive(id,data,now);
        navigation_can.heading = h;
        navigation_can.heading_rx_ms = now;
        navigation_can.heading_valid = 1;
        history[next_heading].sample = h;
        history[next_heading].rx_ms = now;
        history[next_heading].valid = 1;
        next_heading = (next_heading + 1U) % HISTORY_SIZE;
        MatchPose();
    } else if (id == CAN_CHASSIS_CONDITION_ID) {
        NaviState state;
        memcpy(&state, data, sizeof state);
        uint32_t bits;
        memcpy(&bits, data + 4, sizeof bits);
        if (bits == NAVI_YAW_UNAVAILABLE) {
            state.yaw_deg = 0;
            navigation_can.state_yaw_valid = 0;
            navigation_can.yaw_valid = 0;
            memset(encoders,0,sizeof encoders);
            memset(sync4.slots,0,sizeof sync4.slots);
            sync4.valid=sync4.xy=0;
        } else {
            if (MagnitudeBits(state.yaw_deg) >= 0x7f800000U) return;
            navigation_can.state_yaw_valid = 1;
        }
        navigation_can.state = state;
        navigation_can.state_rx_ms = now;
        navigation_can.state_valid = 1;
    } else if (id == CAN_CHASSIS_POSITION_ID) {
        position.x_mm = Navi_GetI24(data);
        position.y_mm = Navi_GetI24(data + 3);
        position.stamp = (uint16_t)(data[6] | (data[7] << 8));
        position.rx_ms = now;
        position.valid = 1;
        MatchPose();
    } else if (id == CAN_GIMBAL_YAW_ID) {
        NaviGimbalYaw yaw;
        memcpy(&yaw, data, sizeof yaw);
        if (MagnitudeBits(yaw.yaw_deg) >= 0x7f800000U) return;
        const uint32_t delta = yaw.sample_ms - navigation_can.yaw.sample_ms;
        if (navigation_can.yaw_valid && (!delta || delta >= 0x80000000U)) return;
        unsigned slot=(yaw.sample_ms>>1)&7;
        encoders[slot].value=yaw;encoders[slot].rx=now;encoders[slot].valid=1;
        AimuReceive(id,data,now);
        navigation_can.yaw = yaw;
        navigation_can.yaw_rx_ms = now;
        navigation_can.yaw_valid = 1;
    } else if(id==0x207 || id==0x208){
        if(id==0x207){
            float a;memcpy(&a,data,4);
            if(MagnitudeBits(a)>0x43340000U)return;
        }else if(data[6]>3 || data[6]==2)return;
        AimuReceive(id,data,now);
    }
}

void NavigationCan_Poll(uint32_t now) {
    if (!can_ready) return;
    // 两板时钟独立，超时只用 H743 接收时间。及时清掉旧样本，防止低 16 位重复。
    if (now - navigation_can.heading_rx_ms >= FEEDBACK_TIMEOUT_MS) {
        navigation_can.heading_valid = 0;
        navigation_can.pose_valid = 0;
    }
    if (now - navigation_can.state_rx_ms >= FEEDBACK_TIMEOUT_MS) {
        navigation_can.state_valid = 0;
        navigation_can.state_yaw_valid = 0;
    }
    if (now - navigation_can.pose_rx_ms >= POSE_TIMEOUT_MS) navigation_can.pose_valid = 0;
    if (now - navigation_can.yaw_rx_ms >= POSE_TIMEOUT_MS) navigation_can.yaw_valid = 0;
    if (now - position.rx_ms >= FEEDBACK_TIMEOUT_MS) position.valid = 0;
    for (unsigned i = 0; i < HISTORY_SIZE; ++i)
        if (now - history[i].rx_ms >= FEEDBACK_TIMEOUT_MS) history[i].valid = 0;

    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0);
    while (count--) {
        FDCAN_RxHeaderTypeDef h;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &h, data) != HAL_OK) break;
        if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN || h.DataLength != FDCAN_DLC_BYTES_8) continue;
        Receive(h.Identifier, data, now);
    }
    navigation_can.pose_yaw_valid=0;
    unsigned slot=(navigation_can.pose.sample_ms>>1)&7;
    if(navigation_can.pose_valid && navigation_can.yaw_valid && encoders[slot].valid &&
       now-encoders[slot].rx<POSE_TIMEOUT_MS &&
       navigation_can.pose.sample_ms==encoders[slot].value.sample_ms){
        navigation_can.pose_yaw=encoders[slot].value;
        navigation_can.pose_yaw_valid=1;
    }
}
