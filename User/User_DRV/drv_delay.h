#ifndef _drv_delay_h_
#define _drv_delay_h_

#include "stm32h7xx_hal.h"

void DWT_Delay_Init();
void system_delay_us (uint32_t time);

#endif
