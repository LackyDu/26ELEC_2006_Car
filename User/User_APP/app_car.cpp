#include "app_car.h"

void Class_Car::TIM_Task_PeriodElapsedCallback()
{
    if (VofaData[17])
    {
        Track_Line_Task();
    }
    else
    {
        Set_Target_Speed(0.0f, 0.0f);
    }
}

void Class_Car::Track_Line_Task()
{
    PID_Turn.Set_Target(0.0f);
    PID_Turn.Set_Now(IR_Line_Tracking.Get_LineOffset());
    PID_Turn.TIM_Calculate_PeriodElapsedCallback();
    Set_Target_Speed(35.0f, PID_Turn.Get_Out());
}

/**
 * @brief 控制交互端初始化
 */
void Class_Car::Init()
{
    Motor_L.Init(&hfdcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA);
    Motor_L.PID_Omega.Init(5.0f, 0.01f, 0.005f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);

    Motor_R.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA);
    Motor_R.PID_Omega.Init(5.0f, 0.01f, 0.005f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01);

    // 缓启停
    td_planner.Init(100.0f,0.01);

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


/**
 * @brief 计算当前加速度
 *
 */
void Class_Car::Get_Actual_Acc()
{
    static float Last_Speed;

    Ave_Acc = (Ave_Speed - Last_Speed) / 0.005f;
    Last_Speed = Ave_Speed;
}

void Class_Car::TIM_5ms_PeriodElapsedCallback()
{
    Get_Actual_Speed();
    Get_Actual_Acc();
    IR_Line_Tracking.TIM_5ms_PeriodElapsedCallback();
    td_planner.TIM_TD_PeriodElapsedCallback(0.005f);
}

void Class_Car::TIM_1ms_PeriodElapsedCallback()
{
    Motor_L.TIM_Calculate_PeriodElapsedCallback();
    Motor_R.TIM_Calculate_PeriodElapsedCallback();

    TIM_1ms_FDCAN_PeriodElapsedCallback();
}
