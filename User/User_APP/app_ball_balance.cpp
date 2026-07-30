#include "app_ball_balance.h"
#include "vofa.h"

void Class_Ball_Balance::TIM_Task_PeriodElapsedCallback()
{
    if (Math_Abs(target_ball_pos - last_target_ball_pos) > 5.0f)
    {
        // 设置目标位置
        PID_Pos.Set_Target(target_ball_pos);

        // 调用快速慢速模式
        Set_PID_Mode(START_MODE);
        vTaskDelay(500);
        Set_PID_Mode(FAST_MODE);

        last_target_ball_pos = target_ball_pos;
    }

    static uint16_t slow_tick;
    if (Math_Abs(target_ball_pos - current_ball_pos) < 100.0f)
    {
        slow_tick++;
        if (slow_tick * 0.005f > 1.5f)
        {
            Set_PID_Mode(SLOW_MODE);
        }
    }
    else
    {
        Set_PID_Mode(FAST_MODE);
        slow_tick = 0;
    }
}

void Class_Ball_Balance::Init()
{
    motor_dm.Init(&hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 5.0f, 10.261194f);
    motor_dm.Set_K_P(3.0f);
    motor_dm.Set_K_D(0.3f);

    motor_dm.FDCAN_Send_Enter();

    // TD规划
    td_planner_pos.Init(800.0f, 0.03f);

    // 小球速度环PID
    PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.2f, 0.005f, 5.0f);
    PID_Pos.Init(0.4f, 0.0f, 0.00002f, 0.0f, 100.0f, 100.0f, 0.005f, 0.0f);
}

void Class_Ball_Balance::Set_PID_Mode(PID_Mode PID_Mode)
{
    tempFloat[8] = PID_Mode;
    switch (PID_Mode)
    {
    case START_MODE:
        {
            PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.3f, 0.005f, 5.0f);
            PID_Pos.Init(1.2f, 0.0f, 0.00005f, 0.0f, 100.0f, 100.0f, 0.005f, 0.0f);
            break;
        }
    case FAST_MODE:
        {
            PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.2f, 0.005f, 5.0f);
            PID_Pos.Init(0.4f, 0.0f, 0.00002f, 0.0f, 100.0f, 100.0f, 0.005f, 0.0f);
            break;
        }
    case SLOW_MODE:
        {
            PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.3f, 0.005f, 5.0f);
            PID_Pos.Init(1.2f, 1.0f, 0.00005f, 0.0f, 100.0f, 150.0f, 0.005f, 0.0f);
            break;
        }
    }
}

void Class_Ball_Balance::TIM_Camera_PeriodElapsedCallback()
{
    // 位置输入到TD规划器
    static float last_vision_pos = -100.0f;
    if (flag_vision_receive)
    {
        if (fabsf(raw_vision_pos - last_vision_pos) > 2.0f)
        {
            td_planner_pos.Set_Target(raw_vision_pos);
            last_vision_pos = raw_vision_pos;
        }
    }
}

void Class_Ball_Balance::Camera_Value_Calculate()
{
    // 得到TD位置
    current_ball_pos = td_planner_pos.Get_Out_Pos();

    // TD速度低通滤波
    static float last_vision_vel = -100.0f;
    float raw_vision_vel = td_planner_pos.Get_Out_Vel();
    const float alpha = 0.1f;
    current_ball_vel = alpha * raw_vision_vel + (1.0f - alpha) * last_vision_vel;
    last_vision_vel = current_ball_vel;
}

void Class_Ball_Balance::TIM_5ms_PeriodElapsedCallback()
{
    // 视觉数据处理
    TIM_Camera_PeriodElapsedCallback();

    // TD规划
    td_planner_pos.TIM_TD_PeriodElapsedCallback(0.005f);

    // 更新位置、速度
    Camera_Value_Calculate();

    // 位置环PID
    PID_Pos.Set_Now(current_ball_pos);
    PID_Pos.TIM_Calculate_PeriodElapsedCallback();
    PID_Speed.Set_Target(PID_Pos.Get_Out());

    // 速度环PID
    PID_Speed.Set_Now(current_ball_vel);
    PID_Speed.TIM_Calculate_PeriodElapsedCallback();
    motor_dm.Set_Control_Angle(PID_Speed.Get_Out());
}

void Class_Ball_Balance::TIM_1ms_PeriodElapsedCallback()
{
    motor_dm.TIM_Send_PeriodElapsedCallback();
}
