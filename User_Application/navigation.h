#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "../User_Algorithm/user_distance_control.h"
#include "../User_Drives/User_Sensor/user_stp23.h"
#include "../User_Drives/User_Peripheral/user_uart.h"

extern UART_DRIVES user_stp_uart[STP23_NUM];
extern STP23_DRIVES user_stp23_num[STP23_NUM];
extern DistanceControl user_distance_control;
extern uint32_t navigation_tx_errors;

void Navigation_Init(void);

#endif
