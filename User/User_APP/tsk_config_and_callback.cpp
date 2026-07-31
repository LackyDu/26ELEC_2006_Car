/**
 * @file tsk_config_and_callback.cpp
 * @brief 用来存放初始化个人定义的回调函数
 *
 */
/* Includes start ------------------------------------------------------------------*/
// .Cpp file:
#include "tsk_config_and_callback.h"         // 包含自定义的头文件

// 添加 .cpp 的头文件
#include "drv_tim_h7.h"
#include "drv_delay.h"
#include "dvc_motor_dji_h7.h"
#include "drv_fdcan_h7.h"
#include "app_car.h"
#include "app_ball_balance.h"

// .C file:
extern "C" {
// 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdint.h"
#include "cmsis_os.h"
#include "usart_communication.h"
#include "dvc_lcd.h"
}

/* Includes end ------------------------------------------------------------------*/

/* 全局初始化完成标志位 ---------------------------------------------------------*/
volatile bool init_finished = false;
volatile bool init_flag = 0;
volatile bool ring_flag = 0;
/* 全局共享变量 ---------------------------------------------------------*/

Class_Car Car;
Class_Ball_Balance Ball_Balance;
float raw_vision_pos;
uint8_t flag_vision_receive;

/**
 * @brief FDCAN1 回调函数
 * @param FDCAN_RxMessage FDCAN1 收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID)
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x201):
            {
                Car.Motor_L.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x202):
            {
                Car.Motor_R.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
}

/**
 * @brief FDCAN2 回调函数
 * @param FDCAN_RxMessage FDCAN2 收到的消息
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID)
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x11):
            {
                Ball_Balance.motor_dm.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
}

/**
 * @brief 初始化任务
 */
void Task_Init()
{
    HAL_Delay(3000);

    // 延时函数初始化
    DWT_Delay_Init();

    // FDCAN 总线初始化
    FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);

    // UART DMA初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1); //配置串口1接收VOFA+
    UART_DMA_Receive_init(&huart7, buffer_receive_7, buffer_receive_length_7);
    UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10);

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    // PWM初始化
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

    // LCD初始化
    LCD_Init();
    LCD_Fill(0, 0,LCD_W, LCD_H,BLACK);

    // 机器人战车!初始化
    Car.Init();
    Ball_Balance.Init();

    init_finished = true;
    init_flag = true;
}

/**
 * @brief Vofa串口数据发送任务 50Hz
 */
void Vofa_Transmit_Task(void* argument)
{
    while (1)
    {
        tempFloat[0] = Car.td_planner.Get_Out_Acc();
        tempFloat[1] = (Car.Motor_L.Get_Now_Distance() + Car.Motor_R.Get_Now_Distance()) / 2.0f;
        tempFloat[2] = Ball_Balance.PID_Speed.Get_Out();
        tempFloat[3] = Ball_Balance.PID_Pos.Get_Out();
        tempFloat[4] = Ball_Balance.td_planner_pos.Get_Out_Vel();
        tempFloat[5] = Ball_Balance.current_ball_vel;
        tempFloat[6] = Vofa_Slider1;
        tempFloat[7] = Ball_Balance.current_ball_pos;

        Vofa_Transmit(&huart1, 9);

        vTaskDelay(20);
    }
}

/**
 * @VOFA控制 10Hz
 */
void Vofa_Control_Task(void* argument)
{
    while (1)
    {
        Ball_Balance.target_ball_pos = Vofa_Slider1;
        vTaskDelay(100);
    }
}

/**
 * 车 200Hz
 */
void Car_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        Car.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * 平衡球 200Hz
 */
void Ball_Balance_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        Ball_Balance.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief 蜂鸣器任务,阴乐任务
 */
void Buzzer_Task(void* argument)
{
    while (1)
    {
        if (init_flag)
        {
            Car.Buzzer.After_Initialization();
            init_flag = 0;
        }
        if (ring_flag)
        {
            Car.Buzzer.Ring_once();
            ring_flag = 0;
        }
        vTaskDelay(50);
    }
}

/**
 * @轨迹规划 200Hz
 */
void Planner_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        Car.TIM_5ms_PeriodElapsedCallback();
        Ball_Balance.TIM_5ms_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief PID计算及CAN发送任务,1000Hz
 */
void PID_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        Car.TIM_1ms_PeriodElapsedCallback();
        Ball_Balance.TIM_1ms_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/**
 * @brief 存活检测
 */
void Alive_Detect_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        // 红外寻迹
        IR_Alive_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

void Menu_Task(void* argument)
{
    while (1)
    {
        LCD_ShowString(120, 72,(uint8_t *)"Time:00", BRRED, BLACK, 24, 0);

        vTaskDelay(100);
    }
}

//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}

void cpp_Get_IR_Digital_Value(uint8_t i, uint8_t Digital)
{
    Car.IR_Line_Tracking.Digital[i] = Digital;
}
