#ifndef _APP_BALL_BALANCE_H
#define _APP_BALL_BALANCE_H

#include "dvc_motor_dm_h7.h"
#include "alg_TD.h"

class Class_Ball_Balance
{
public:
    Class_Motor_DM_Normal motor_dm;
    Class_TD td_planner_pos;
    Class_PID PID_Speed;
    Class_PID PID_Pos;
    float current_ball_pos, current_ball_vel;

    void Init();
    void Camera_Value_Calculate();
    void TIM_Camera_PeriodElapsedCallback();
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
};

#endif
