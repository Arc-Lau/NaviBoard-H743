#include "bsp.h"
#include "../../NaviCan.h"
#include <assert.h>
#include <stdio.h>

UART_HandleTypeDef huart1, huart2, huart3, huart4, huart5, huart6, huart7, huart8, hlpuart1;
static UART_HandleTypeDef *ports[] = {
    &huart1, &huart2, &huart3, &huart4, &huart5, &huart6, &huart7, &huart8
};
static DMA_HandleTypeDef dma[8];
static uint32_t now, sends;
static uint8_t packet[NV4_FRAME_SIZE];
FDCAN_HandleTypeDef hfdcan2 = {HAL_FDCAN_STATE_READY};
static FDCAN_RxHeaderTypeDef rx;
static uint8_t payload[8];
static unsigned filters;
static int pending, fail_start, started;

int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *f) {
    assert(can == &hfdcan2 && f->IdType == FDCAN_STANDARD_ID && f->FilterIndex == filters);
    assert(f->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    if (filters == 0) {
        assert(f->FilterType == FDCAN_FILTER_DUAL && f->FilterID1 == 0x202 && f->FilterID2 == 0x203);
    } else if(filters==2) {
        assert(f->FilterType==FDCAN_FILTER_DUAL && f->FilterID1==0x207 && f->FilterID2==0x208);
    } else {
        assert(f->FilterType == FDCAN_FILTER_DUAL && f->FilterID1 == 0x205 && f->FilterID2 == 0x206);
    }
    ++filters;
    return HAL_OK;
}
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *can, unsigned a, unsigned b, unsigned c, unsigned d) {
    assert(can == &hfdcan2 && a == FDCAN_REJECT && b == FDCAN_REJECT);
    assert(c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    return HAL_OK;
}
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *can) {
    assert(can == &hfdcan2 && filters == 3);
    started = !fail_start;
    return fail_start;
}
unsigned HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *can, unsigned fifo) {
    assert(can == &hfdcan2 && started && fifo == FDCAN_RX_FIFO0);
    return pending;
}
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *can, unsigned fifo, FDCAN_RxHeaderTypeDef *h, uint8_t *p) {
    assert(HAL_FDCAN_GetRxFifoFillLevel(can, fifo));
    *h = rx;
    memcpy(p, payload, 8);
    pending = 0;
    return HAL_OK;
}
static void heading(unsigned id, float degrees, unsigned dlc) {
    rx = (FDCAN_RxHeaderTypeDef){.Identifier = id, .DataLength = dlc};
    const NaviHeading sample = {degrees, now + 12345};
    memcpy(payload, &sample, 8);
    pending = 1;
    LOOP_EVENT_Handle();
    assert(!pending);
}
static void receive_frame(unsigned id, const void *bytes, uint32_t ms) {
    rx = (FDCAN_RxHeaderTypeDef){.Identifier = id, .DataLength = 8};
    memcpy(payload, bytes, 8);
    pending = 1;
    NavigationCan_Poll(ms);
    assert(!pending);
}

static void test_can_odometry(void) {
    NavigationCan_Init();
    NavigationCan *c = &navigation_can;
    uint8_t data[8];
    assert(!Navi_PackPosition(data, 8388608, 0, 0));
    assert(!Navi_PackPosition(data, 0, -8388609, 0));
    assert(Navi_PackPosition(data, -8388608, 8388607, 0x1234fffeU));
    const uint8_t expected[] = {0, 0, 0x80, 0xff, 0xff, 0x7f, 0xfe, 0xff};
    assert(!memcmp(data, expected, 8));
    receive_frame(0x202, &(NaviHeading){-179, 0x1234fffeU}, 100);
    receive_frame(0x202, &(NaviHeading){180, 0x12350000U}, 102);
    receive_frame(0x205, data, 103);
    assert(c->pose_valid && c->pose.sample_ms == 0x1234fffeU && c->pose.heading_deg == -179);
    assert(c->pose.x_mm == -8388608 && c->pose.y_mm == 8388607 && c->heading.heading_deg == 180);
    receive_frame(0x203, &(NaviState){-800, 240, -720.5f}, 104);
    receive_frame(0x203, &(NaviState){1, 1, INFINITY}, 105);
    assert(c->state_valid && c->state.vx_current == -800 && c->state.vy_current == 240);
    assert(c->state_yaw_valid && c->state.yaw_deg == -720.5f && c->state_rx_ms == 104);
    // 先到位置，后到匹配航向。中间的其他航向不能与该位置拼接。
    assert(Navi_PackPosition(data, -1234, 5678, 0x12350008U));
    receive_frame(0x205, data, 108);
    receive_frame(0x202, &(NaviHeading){22, 0x12350006U}, 109);
    assert(c->pose.sample_ms == 0x1234fffeU);
    receive_frame(0x202, &(NaviHeading){23, 0x12350008U}, 110);
    assert(c->pose_valid && c->pose.sample_ms == 0x12350008U && c->pose.heading_deg == 23);
    assert(c->pose.x_mm == -1234 && c->pose.y_mm == 5678);
    receive_frame(0x205, data, 111);
    assert(c->pose_rx_ms == 108);
    for (unsigned t = 114; t <= 138; t += 2) {
        receive_frame(0x202, &(NaviHeading){1, 0x12350008U + t - 110}, t);
        assert(!c->state_valid && c->heading_valid && c->pose_valid == (t < 138));
    }
    // 丢失配对帧，超过 10 ms 后不能再复用相同的低 16 位。
    receive_frame(0x205, data, 139);
    receive_frame(0x202, &(NaviHeading){11, 0x12360008U}, 149);
    assert(!c->pose_valid);
    receive_frame(0x205, data, 159);
    assert(!c->pose_valid && !c->heading_valid);
    // 两板的 32 位时钟独立回绕，断线后允许底盘从零重新计时。
    receive_frame(0x202, &(NaviHeading){12, UINT32_MAX - 5U}, UINT32_MAX - 4U);
    assert(Navi_PackPosition(data, 101, -1, UINT32_MAX - 5U));
    receive_frame(0x205, data, UINT32_MAX - 3U);
    assert(c->pose_valid && c->pose.y_mm == -1);
    receive_frame(0x202, &(NaviHeading){13, 0}, 1);
    receive_frame(0x202, &(NaviHeading){14, 4}, 5);
    assert(Navi_PackPosition(data, 102, -2, 4));
    receive_frame(0x205, data, 5);
    assert(c->pose_valid && c->pose.sample_ms == 4 && c->pose.x_mm == 102);
    NavigationCan_Poll(15);
    assert(!c->pose_valid && !c->heading_valid);
    receive_frame(0x202, &(NaviHeading){0, 0}, 16);
    assert(Navi_PackPosition(data, 0, 0, 0));
    receive_frame(0x205, data, 16);
    assert(c->pose_valid && c->pose.sample_ms == 0 && c->pose.heading_deg == 0);
    puts("PASS: CAN2 filters, signed position, timestamps, reverse order, timeout and recovery");
}

static unsigned get16(unsigned pos) {
    return packet[pos] | (packet[pos + 1] << 8);
}
static uint32_t get32(unsigned pos) {
    return get16(pos) | ((uint32_t)get16(pos + 2) << 16);
}
static void check_heading(unsigned valid, int angle) {
    assert(!memcmp(packet, "NV\4", 3) && packet[3] == valid && (int16_t)get16(20) == angle);
    printf("%u ms:", (unsigned)now);
    for (unsigned i = 0; i < sizeof packet; ++i) printf(" %02X", packet[i]);
    puts("");
}

void Error_Handler(void) { abort(); }
uint32_t HAL_GetTick(void) { return now; }

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *port, uint8_t *buf, uint16_t n) {
    port->hdmarx->buffer = buf;
    port->hdmarx->remaining = n;
    return HAL_OK;
}

static unsigned aborts;
int HAL_UART_AbortTransmit(UART_HandleTypeDef *port) {
    assert(port == &hlpuart1 && port->gState == HAL_UART_STATE_BUSY_TX);
    ++aborts;
    port->gState = HAL_UART_STATE_READY;
    return HAL_OK;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *port, uint8_t *data, uint16_t n) {
    assert(port->gState == HAL_UART_STATE_READY);
    assert(port == &hlpuart1 && n == sizeof packet);
    memcpy(packet, data, n);
    ++sends;
    // 校验包含 CRC 在内的整帧余数。线上 CRC 为小端，计算余数时先送高字节。
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < n; ++i) {
        uint8_t b = packet[i < n-2U ? i : 2U*n-3U-i];
        for (unsigned bit = 0x80; bit; bit >>= 1) {
            int feedback = !!(crc & 0x8000U) ^ !!(b & bit);
            crc = (uint16_t)(crc << 1);
            if (feedback) crc ^= 0x1021U;
        }
    }
    assert(crc == 0);
    return HAL_OK;
}

// 模拟循环 DMA、半满/全满和 IDLE 通知，包含在同一位置重复通知的情况。
static void input(unsigned ch, const uint8_t *bytes, unsigned size) {
    DMA_HandleTypeDef *d = &dma[ch];
    while (size--) {
        d->buffer[UART_BUFFER_SIZE - d->remaining] = *bytes++;
        if (--d->remaining == 0) {
            d->remaining = UART_BUFFER_SIZE;
            HAL_UARTEx_RxEventCallback(ports[ch], UART_BUFFER_SIZE);
        } else if (d->remaining == UART_BUFFER_SIZE / 2) {
            HAL_UARTEx_RxEventCallback(ports[ch], UART_BUFFER_SIZE / 2);
        }
    }
    HAL_UARTEx_RxEventCallback(ports[ch], UART_BUFFER_SIZE - d->remaining);
}

static void set_frame(uint8_t *frame, unsigned distance) {
    memset(frame, 0, 47);
    frame[0] = 0x54; frame[1] = 0x2c; frame[2] = 0x34; frame[3] = 0x12;
    for (unsigned i = 0; i < 12; ++i) {
        frame[6 + i * 3] = (uint8_t)distance;
        frame[7 + i * 3] = distance >> 8;
        frame[8 + i * 3] = 20;
    }
}

static void init_navigation(void) {
    for (unsigned i = 0; i < 8; ++i) {
        dma[i].Init.Mode = DMA_CIRCULAR;
        ports[i]->hdmarx = &dma[i];
    }
    Navigation_Init();
}

static void test_nv3_yaw(void) {
    init_navigation();
    NavigationCan *c = &navigation_can;
    uint8_t data[8];
    const uint32_t stamp = 0xfffffffaU;
    assert(Navi_PackPosition(data, -1234, 5678, stamp));
    receive_frame(0x206, &(NaviGimbalYaw){-720.5f, stamp}, 1);
    receive_frame(0x205, data, 2);
    assert(c->yaw_valid && !c->pose_yaw_valid);
    receive_frame(0x202, &(NaviHeading){-89.75f, stamp}, 3);
    receive_frame(0x203, &(NaviState){-800, 240, -721.0f}, 4);
    receive_frame(0x202, &(NaviHeading){90, stamp + 2}, 4);
    assert(c->pose_yaw_valid && c->yaw.yaw_deg == -720.5f);
    user_stp23_num[0].distance = 1234;
    user_stp23_num[7].distance = 4321;
    now = 5;
    LOOP_EVENT_Handle();
    check_heading(15, 9000);
    assert(get16(4) == 1234 && get16(18) == 4321 && (int16_t)get16(22) == -8975);
    assert((int32_t)get32(24) == -1234 && get32(28) == 5678 && get32(32) == stamp);
    assert(get32(36) == 0xc4342000U); // -720.5f, independent of latest 0x203
    assert((int16_t)get16(40) == -800 && get16(42) == 240 && get32(44) == 5);

    // 正常顺序，时间戳跨越 32 位回绕。禁止借用旧角度或仅低 16 位一致的角度。
    receive_frame(0x202, &(NaviHeading){0, 4}, 8);
    assert(Navi_PackPosition(data, 0, 0, 4));
    receive_frame(0x205, data, 9);
    receive_frame(0x206, &(NaviGimbalYaw){1, 0xffff0004U}, 9);
    receive_frame(0x206, &(NaviGimbalYaw){NAN, 4}, 9);
    assert(c->pose_valid && !c->pose_yaw_valid && c->yaw.sample_ms == stamp);
    now = 10;
    LOOP_EVENT_Handle();
    check_heading(11, 0);
    assert(get32(32) == 4 && !get32(36));
    receive_frame(0x206, &(NaviGimbalYaw){0, 4}, 11);
    receive_frame(0x206, &(NaviGimbalYaw){42, 4}, 12);
    assert(c->pose_yaw_valid && c->yaw_rx_ms == 11 && c->yaw.yaw_deg == 0);
    now = 15;
    LOOP_EVENT_Handle();
    check_heading(7, 0);
    assert(!get32(36) && !get32(40));

    // 只有 Yaw 断线时，速度和底盘位姿仍可用。
    NaviState state = {123, -456, 0};
    const uint32_t unavailable = NAVI_YAW_UNAVAILABLE;
    memcpy(&state.yaw_deg, &unavailable, 4);
    receive_frame(0x203, &state, 16);
    receive_frame(0x202, &(NaviHeading){5, 14}, 17);
    assert(c->state_valid && !c->state_yaw_valid && !c->yaw_valid && !c->pose_yaw_valid);
    now = 20;
    LOOP_EVENT_Handle();
    check_heading(11, 500);
    assert(get16(40) == 123 && (int16_t)get16(42) == -456 && !get32(36));
    receive_frame(0x206, &(NaviGimbalYaw){12, 14}, 21);
    assert(!c->pose_yaw_valid);
    assert(Navi_PackPosition(data, 4, -2, 14));
    receive_frame(0x205, data, 22);
    assert(c->pose_yaw_valid && c->yaw.yaw_deg == 12);
    now = 51;
    LOOP_EVENT_Handle();
    check_heading(0, 0);
    assert(!c->yaw_valid && !c->pose_yaw_valid);
    for (unsigned i = 20; i < 44; ++i) assert(!packet[i]);
    assert(get16(4) == 1234 && get16(18) == 4321);
    puts("PASS: NV3 synchronized yaw, stale/invalid rejection, signed fields, recovery and CRC");
}

static void test_stream(void) {
    uint8_t f[47];
    init_navigation();
    if (fail_start) {
        for (now = 0; now <= 1000; ++now) {
            LOOP_EVENT_Handle();
            assert(sends == now / TELEMETRY_PERIOD_MS);
        }
        check_heading(0, 0);
        for (unsigned i = 4; i < 20; ++i) assert(!packet[i]);
        puts("PASS: CAN2 start failed, no lasers, continuous UART output");
        return;
    }
    assert(delta_angle_fortest == 0.45f);
    // 固定零偏角，只检查安装方向。按逆序输入，发送顺序仍须为 L1..L8。
    delta_angle_fortest = 0;
    for (int i = 7; i >= 0; --i) {
        assert(user_stp23_num[i].id == i + 1);
        assert(user_stp23_num[i].uart->huart == ports[i]);
        set_frame(f, (i + 1) * 100 + 5);
        input(i, f, 19);
        LOOP_EVENT_Handle();
        assert(user_stp23_num[i].distance == 0);
        input(i, f + 19, 28);
        LOOP_EVENT_Handle();
        assert(user_distance_control.circle[45 * PRECISION_CIR * i] == (i + 1) * 100 + 5);
    }
    // 原 STP23 驱动每次回调取最后一个完整帧。覆盖 DMA 及软件环形缓冲区回绕。
    for (unsigned i = 0; i < 8; ++i) {
        for (int j = 0; j < 3; ++j) {
            set_frame(f, 999);
            for (int k = 0; k < 9; ++k) input(i, f, 47);
            set_frame(f, (i + 1) * 100 + 5);
            input(i, f, 47);
            LOOP_EVENT_Handle();
        }
    }
    assert(!sends);
    for (unsigned i = 0; i < 8; ++i) {
        const STP23_DRIVES *s = &user_stp23_num[i];
        assert(s->temperature == 0x1234 && s->raw_distance[11] == (i + 1) * 100 + 5);
        assert(user_stp_uart[i].rx_overflow_bytes == 0);
    }
    now = 100;
    LOOP_EVENT_Handle();
    assert(sends == 1 && user_distance_control.obstacle.count == 0);
    check_heading(0, 0);
    for (unsigned i = 0; i < 8; ++i) assert(get16(4 + 2*i) == 100 * (i + 1) + 5);
    now = 101;
    heading(0x202, -89.75f, 8);
    heading(0x204, 75, 8);
    heading(0x202, 45, 7);
    heading(0x202, NAN, 8);
    heading(0x202, 181, 8);
    now = 110;
    LOOP_EVENT_Handle();
    assert(sends == 2);
    check_heading(1, -8975);
    now = 111;
    heading(0x202, 90, 8);
    HAL_UART_ErrorCallback(&huart8);
    LOOP_EVENT_Handle();
    assert(user_stp_uart[7].rx_error_count == 1 && !user_stp_uart[7].rx_recovery_pending);
    SysTick_Handle();
    assert(delta_angle_fortest == 0.5f);
    set_frame(f, 3000);
    input(7, f, 47);
    set_frame(f, 1200);
    // 后六个距离为零，原驱动仍按 12 点计算平均值。
    memset(f + 6 + 6 * 3, 0, 6 * 3);
    input(0, f, 47);
    now = 121;
    LOOP_EVENT_Handle();
    check_heading(0, 0);
    assert(get16(18) == 3000 && get16(4) == 600);
    assert(user_distance_control.delta_angle_old[8] == 0.5f);
    assert(user_distance_control.delta_angle_old[1] == 0.5f);
    assert(user_distance_control.delta_angle_old[7] == 0);
    assert(user_distance_control.circle[1262] == 3000 && user_distance_control.circle[0] == 1200);
    now = 600;
    heading(0x202, 90, 8);
    check_heading(1, 9000);
    assert(get16(4) == 600 && get16(18) == 3000);
    for (unsigned i = 1; i < 7; ++i) assert(get16(4 + 2*i) == 100 * (i + 1) + 5);
    delta_angle_fortest = 369.5f;
    SysTick_Handle();
    assert(delta_angle_fortest == 0);
    hlpuart1.gState = HAL_UART_STATE_BUSY_TX;
    now = 600 + TELEMETRY_PERIOD_MS - 1;
    LOOP_EVENT_Handle();
    assert(!aborts && sends == 4);
    now = 700;
    heading(0x202, 0, 8);
    check_heading(1, 0);
    assert(navigation_tx_errors == 1 && aborts == 1 && sends == 5);
    now = 800;
    LOOP_EVENT_Handle();
    check_heading(0, 0);
    assert(navigation_tx_errors == 1 && aborts == 1 && sends == 6);
}

static void test_map(void) {
    DistanceControl map = {0};
    CartesianCoord_Point v = {0};
    map.circle[0] = 500;
    map.circle[359] = 700;
    // 原 filtration 按 360 点循环，包含零值。
    Circle_Handle(&map, 1000, &v);
    assert(map.circle_filtered[0] == 240 && map.circle_filtered[360] == 240);
    assert(map.obstacle.count == 24);
    Delta_Angle_Update(359);
    Delta_Angle_Update(2);
    assert(user_distance_control.delta_angle == 1);
    CartesianCoord_Point x = {1, 0, 0};
    RotateZ_Cartesian(&x, 90, &x);
    assert(fabsf(x.x) < 1e-5f && fabsf(x.y - 1) < 1e-5f);
}

static float getfloat(unsigned offset){
    float v;memcpy(&v,packet+offset,4);return v;
}
static void test_imu(void){
    init_navigation();
    uint32_t epoch=0xfffffffcU;
    uint8_t xy[8];
    Navi_PackPosition(xy,5,7,epoch);
    for(unsigned i=0;i<3;i++){
        uint32_t stamp=epoch+i*2;
        uint8_t status[8]={100,0,0xb8,0x0b,(uint8_t)stamp,(uint8_t)(stamp>>8),3,i};
        now=1+i*2;
        receive_frame(0x202,&(NaviHeading){0,stamp},now);
        receive_frame(0x203,&(NaviState){-1000,0,100+i},now);
        if(!i)receive_frame(0x205,xy,now);
        receive_frame(0x208,status,now);
        receive_frame(0x207,&(NaviHeading){i==0?179:(i==1?-180:-179),stamp},now);
        receive_frame(0x206,&(NaviGimbalYaw){100+i,stamp},now);
    }
    LOOP_EVENT_Handle();check_heading(15,0);
    assert(packet[48]==15 && get16(50)==3000 && getfloat(56)==10 && getfloat(52)==-179);
    assert(getfloat(36)==100 && getfloat(60)==102 && get32(68)==0 && getfloat(64)==0);
    assert(fabsf(getfloat(72)-.004f)<.00001f && packet[81]==1);
    now=7;
    receive_frame(0x202,&(NaviHeading){0,2},now);
    receive_frame(0x206,&(NaviGimbalYaw){104,2},now);
    receive_frame(0x207,&(NaviHeading){-179,2},now);
    receive_frame(0x208,(uint8_t[]){0,0,0,0,4,0,3,4},now);
    now=10;LOOP_EVENT_Handle();assert(get32(68)==0);
    receive_frame(0x208,(uint8_t[]){0,0,0,0,2,0,3,3},now);
    now=15;LOOP_EVENT_Handle();assert(getfloat(64)==-2 && get32(68)==2);
    now=20;LOOP_EVENT_Handle();assert(packet[48]==0 && packet[80]==255);
    puts("PASS: NV4 alignment, +/-180 and clock wrap, old pose Yaw, velocity, mismatched status, timeout");
}
int main(int argc, char **argv) {
    if(argc==2 && !strcmp(argv[1],"nv4-imu")){test_imu();return 0;}
    if (argc == 2 && strcmp(argv[1], "nv3-yaw") == 0) {
        test_nv3_yaw();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "can-odometry") == 0) {
        test_can_odometry();
        return 0;
    }
    fail_start = argc == 2 && strcmp(argv[1], "fail-start") == 0;
    test_stream();
    test_map();
    puts("PASS: L1-L8 mapping, DMA, STP23 averaging, LPUART, test angle and original filtering");
    return 0;
}
