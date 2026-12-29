#ifndef USER_BSP_H
#define USER_BSP_H

#include "main.h"
#include "bsp_config.h"
#include "../../User_Architect/user_systick.h"
#include "../../User_Application/navigation.h"

#define MAX_LOOP_EVENT 32
typedef void (*LOOP_Event)(void);
extern LOOP_Event loop_event[MAX_LOOP_EVENT];
extern uint8_t loop_event_num;
void LOOP_EVENT_Handle(void);

#endif
