#ifndef _APP_BALL_BALANCE_H
#define _APP_BALL_BALANCE_H

#include "dvc_motor_dm_h7.h"
#include "alg_TD.h"
#include "app_car.h"
#include "usart_communication.h"

extern Class_Car Car;
extern float raw_vision_pos;
extern uint8_t flag_vision_receive;

enum PID_Mode
{
    START_MODE,
    BALANCE_MODE,
};

class Class_Ball_Balance
{
public:
    Class_Motor_DM_Normal motor_dm;
    Class_TD td_planner_pos;
    Class_PID PID_Speed;
    Class_PID PID_Pos;
    float current_ball_pos, current_ball_vel;
    float target_ball_pos = 315.0f, last_target_ball_pos;

    void TIM_Task_PeriodElapsedCallback();

    void Init();
    void Set_PID_Mode(PID_Mode PID_Mode);
    void Camera_Value_Calculate();
    void TIM_Camera_PeriodElapsedCallback();
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
};

#endif
