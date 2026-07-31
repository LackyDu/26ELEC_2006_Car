#ifndef _APP_CAR_H
#define _APP_CAR_H

#include "dvc_motor_dji_h7.h"
#include "dvc_motor_dm_h7.h"
#include "drv_buzzer.h"
#include "dvc_IR_Line_Tracking.h"
#include "alg_TD.h"
#include "app_menu.h"

extern TASK_MODE Task_Mode;

/**
 * @brief 控制对象
 *
 */
class Class_Car
{
public:
    // 蜂鸣器
    Class_Buzzer Buzzer;

    // 底盘
    Class_Motor_DJI_C610 Motor_L, Motor_R;
    Class_TD td_planner;
    float Left_Speed, Right_Speed;
    float Ave_Speed, Dif_Speed;
    float Ave_Distance;

    // 寻迹
    Class_IR_Line_Tracking IR_Line_Tracking;
    Class_PID PID_Turn;

    void TIM_Task_PeriodElapsedCallback();
    void Track_Line_Task(float Target_Speed);

    void Init();
    void Set_Target_Speed(float Ave_Target_Speed, float Dif_Target_Speed);
    void Get_Actual_Speed();
    void TIM_1ms_PeriodElapsedCallback();
    void TIM_5ms_PeriodElapsedCallback();
};


#endif
