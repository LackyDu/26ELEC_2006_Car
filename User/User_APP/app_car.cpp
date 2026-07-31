#include "app_car.h"

uint8_t flag_move;

//========================================================================
//=========================== 以下是小车任务相关 ============================
//========================================================================
void Class_Car::TIM_Task_PeriodElapsedCallback()
{
    if (flag_move)
    {
        switch (Task_Mode)
        {
        case TASK_2:
            {
                Track_Line_Task(35.0f);
                if ((Motor_L.Get_Now_Distance() - Motor_R.Get_Now_Distance()) / 2.0f > 561.0f)
                {
                    flag_move = 0;
                }
                break;
            }
        case TASK_3:
            {
                Set_Target_Speed(0.0f, 0.0f);
                break;
            }
        case TASK_4:
        case TASK_5:
        case TASK_6:
            {
                Track_Line_Task(25.0f);
                if ((Motor_L.Get_Now_Distance() - Motor_R.Get_Now_Distance()) / 2.0f > 563.0f)
                {
                    flag_move = 0;
                }
                break;
            }
        }
    }
    else
    {
        Motor_L.Set_Angle_Zero();
        Motor_R.Set_Angle_Zero();
        if (Task_Mode == TASK_3)
        {
            Set_Target_Speed(0.0f, 0.0f);
        }
        else
        {
            Track_Line_Task(0.0f);
        }
    }
}

/**
 * @brief 寻迹任务
 */
void Class_Car::Track_Line_Task(float Target_Speed)
{
    Set_Target_Speed(Target_Speed, PID_Turn.Get_Out());
}

//========================================================================
//=========================== 以下是小车控制相关 ============================
//========================================================================
/**
 * @brief 控制交互端初始化
 */
void Class_Car::Init()
{
    Motor_L.Init(&hfdcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA);
    Motor_L.PID_Omega.Init(5.0f, 0.0f, 0.0f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);

    Motor_R.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA);
    Motor_R.PID_Omega.Init(5.0f, 0.01f, 0.005f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01);

    // 缓启停
    td_planner.Init(60.0f, 0.01);

    // 寻迹
    IR_Line_Tracking.Init();
    PID_Turn.Init(2.5f, 0.0f, 0.01f, 0.0f, 0.0f, 300.0f);
}

/**
 * @brief 逆解算目标平局速度/差分速度
 *
 * @param Ave_Target_Speed 平均速度
 * @param Dif_Target_Speed 差分速度
 */
void Class_Car::Set_Target_Speed(float Ave_Target_Speed, float Dif_Target_Speed)
{
    // 提取出平滑后的车速
    td_planner.Set_Target(Ave_Target_Speed);
    float Smooth_Ave_Speed = td_planner.Get_Out_Pos();

    float Left_Target_Speed = Smooth_Ave_Speed + (Dif_Target_Speed / 2.0f);
    float Right_Target_Speed = Smooth_Ave_Speed - (Dif_Target_Speed / 2.0f);

    Motor_L.Set_Target_Speed(Left_Target_Speed);
    Motor_R.Set_Target_Speed(-Right_Target_Speed);
}

/**
 * @brief 正解算当前实际速度
 *
 */
void Class_Car::Get_Actual_Speed()
{
    Left_Speed = Motor_L.Get_Now_Speed();
    Right_Speed = -Motor_R.Get_Now_Speed();

    Ave_Speed = (Left_Speed + Right_Speed) / 2.0f;
    Dif_Speed = Left_Speed - Right_Speed;
}

void Class_Car::TIM_5ms_PeriodElapsedCallback()
{
    // 计算实际速度、距离
    Get_Actual_Speed();

    // 寻迹计算
    IR_Line_Tracking.TIM_5ms_PeriodElapsedCallback();

    // 缓启停
    td_planner.TIM_TD_PeriodElapsedCallback(0.005f);

    // 寻迹计算
    PID_Turn.Set_Target(0.0f);
    PID_Turn.Set_Now(IR_Line_Tracking.Get_LineOffset());
    PID_Turn.TIM_Calculate_PeriodElapsedCallback();
}

void Class_Car::TIM_1ms_PeriodElapsedCallback()
{
    Motor_L.TIM_Calculate_PeriodElapsedCallback();
    Motor_R.TIM_Calculate_PeriodElapsedCallback();

    TIM_1ms_FDCAN_PeriodElapsedCallback();
}
