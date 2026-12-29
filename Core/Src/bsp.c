#include "bsp.h"

LOOP_Event loop_event[MAX_LOOP_EVENT];
uint8_t loop_event_num;

void LOOP_EVENT_Handle(void) {
    for (uint8_t i = 0; i < loop_event_num; ++i) {
        loop_event[i]();
    }
}
