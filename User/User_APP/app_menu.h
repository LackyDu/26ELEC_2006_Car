#ifndef _APP_MENU_H
#define _APP_MENU_H

#include "dvc_lcd.h"
#include "drv_math.h"

extern uint16_t time_second;
extern uint8_t flag_move;

enum TASK_MODE
{
    Task_NoTask,
    TASK_2,
    TASK_3,
    TASK_4,
    TASK_5,
    TASK_6,
};


void TIM_Menu_PeriodElapsedCallback();

#endif