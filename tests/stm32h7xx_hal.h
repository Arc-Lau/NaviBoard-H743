// 仅用于主机测试，固件构建不包含此目录。
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include "cmsis_compiler.h" // 先声明 CMSIS 内联函数，再替换主机上的中断操作。
#define HAL_UART_MODULE_ENABLED
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
#define HAL_UART_STATE_BUSY_TX 1
#define HAL_UART_ERROR_DMA 1
#define DMA_CIRCULAR 1
#define HAL_UART_RXEVENT_HT 1
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
#define __HAL_DMA_DISABLE_IT(dma, it) ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(port) ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#define HAL_UARTEx_GetRxEventType(port) 0
#define HAL_UART_AbortReceive(port) HAL_OK
#define HAL_UART_Transmit_DMA(port, data, len) ((void)(data), (void)(len), abort(), 1)

typedef struct {
    struct { int Mode; } Init;
    uint8_t *buffer;
    unsigned remaining;
} DMA_HandleTypeDef;

typedef struct {
    DMA_HandleTypeDef *hdmarx;
    unsigned gState, ErrorCode;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_AbortTransmit(UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);

#define HAL_FDCAN_STATE_READY 1U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_FILTER_DUAL 1U
#define FDCAN_FILTER_MASK 2U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_REJECT 2U
#define FDCAN_REJECT_REMOTE 1U
#define FDCAN_RX_FIFO0 0x40U
typedef struct {
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, FDFormat, DataLength;
} FDCAN_RxHeaderTypeDef;
typedef struct { unsigned State; } FDCAN_HandleTypeDef;
int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *);
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, unsigned, unsigned, unsigned, unsigned);
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
unsigned HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, unsigned);
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, unsigned, FDCAN_RxHeaderTypeDef *, uint8_t *);
