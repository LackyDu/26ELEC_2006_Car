/**
* @file tsk_config_and_callback
 * @brief 临时任务调度测试用函数, 后续用来存放个人定义的回调函数以及若干任务
 *
 */

#ifndef TSK_CONFIG_AND_CALLBACK_H
#define TSK_CONFIG_AND_CALLBACK_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

#ifdef __cplusplus
extern "C" {
#endif

    void Task_Init();

    /*________________C++接口函数_______________*/
    void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
    void cpp_Get_IR_Digital_Value(uint8_t i, uint8_t Digital);
    /*________________C++接口函数_______________*/

    /*________________任务函数_______________*/
    void Vofa_Transmit_Task(void *argument);
    void Buzzer_Task(void *argument);
    void PID_Calculate_Task(void *argument);
    void Planner_Calculate_Task(void *argument);
    void Vofa_Control_Task(void *argument);
    void Car_Task(void* argument);
    void Ball_Balance_Task(void* argument);
    void Alive_Detect_Task(void* argument);
    void Menu_Task(void* argument);
    /*________________任务函数_______________*/

#ifdef __cplusplus
}
#endif
#endif

