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
static uint8_t packet[24];
FDCAN_HandleTypeDef hfdcan2 = {HAL_FDCAN_STATE_READY};
static FDCAN_RxHeaderTypeDef rx;
static NaviHeading sample;
static int pending, fail_start, started;

int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, const FDCAN_FilterTypeDef *f) {
    assert(can == &hfdcan2 && f->IdType == FDCAN_STANDARD_ID && f->FilterIndex == 0);
    assert(f->FilterType == FDCAN_FILTER_MASK && f->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    assert(f->FilterID1 == 0x202 && f->FilterID2 == 0x7ff);
    return HAL_OK;
}
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *can, unsigned a, unsigned b, unsigned c, unsigned d) {
    assert(can == &hfdcan2 && a == FDCAN_REJECT && b == FDCAN_REJECT);
    assert(c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    return HAL_OK;
}
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *can) {
    assert(can == &hfdcan2);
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
    memcpy(p, &sample, 8);
    pending = 0;
    return HAL_OK;
}
static void heading(unsigned id, float degrees, unsigned dlc) {
    rx = (FDCAN_RxHeaderTypeDef){.Identifier = id, .DataLength = dlc};
    sample = (NaviHeading){degrees, now + 12345};
    pending = 1;
    LOOP_EVENT_Handle();
    assert(!pending);
}
static unsigned get16(unsigned pos) {
    return packet[pos] | (packet[pos + 1] << 8);
}
static void check_heading(unsigned valid, int angle) {
    assert(!memcmp(packet, "NV\2", 3) && packet[3] == valid && (int16_t)get16(20) == angle);
    printf("%u ms:", (unsigned)now);
    for (unsigned i = 0; i < sizeof packet; ++i) printf(" %02X", packet[i]);
    puts("");
}
#ifdef CHECK_ESP
void esp_receive(const uint8_t *frame, uint32_t ms);
#endif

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
#ifdef CHECK_ESP
    if (!fail_start) esp_receive(packet, now);
#endif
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

static void test_stream(void) {
    uint8_t f[47];
    for (unsigned i = 0; i < 8; ++i) {
        dma[i].Init.Mode = DMA_CIRCULAR;
        ports[i]->hdmarx = &dma[i];
    }
    Navigation_Init();
    if (fail_start) {
        for (now = 0; now <= 1000; ++now) {
            LOOP_EVENT_Handle();
            assert(sends == now / 100);
        }
        check_heading(0, 0);
        for (unsigned i = 4; i < 20; ++i) assert(!packet[i]);
        puts("PASS: CAN2 start failed, no lasers, 10 UART frames in 1 s");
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
    now = 191;
    heading(0x202, -89.75f, 8);
    heading(0x203, 75, 8);
    heading(0x202, 45, 7);
    heading(0x202, NAN, 8);
    heading(0x202, 181, 8);
    now = 200;
    LOOP_EVENT_Handle();
    assert(sends == 2);
    check_heading(1, -8975);
    now = 290;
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
    now = 300;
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
    now = 699;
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

int main(int argc, char **argv) {
    fail_start = argc == 2 && strcmp(argv[1], "fail-start") == 0;
    test_stream();
    test_map();
    puts("PASS: L1-L8 mapping, DMA, STP23 averaging, LPUART, test angle and original filtering");
    return 0;
}
