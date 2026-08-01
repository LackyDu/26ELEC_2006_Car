#include "app_ball_balance.h"
#include "vofa.h"

//========================================================================
//========================== 以下是平衡球任务相关 ===========================
//========================================================================
void Class_Ball_Balance::TIM_Task_PeriodElapsedCallback()
{
    // 动态更新目标
    if (Math_Abs(target_ball_pos - last_target_ball_pos) > 1.0f)
    {
        // 设置目标位置
        PID_Pos.Set_Target(target_ball_pos);

        // 调用平衡模式
        Set_PID_Mode(START_MODE);
        vTaskDelay(300);
        Set_PID_Mode(BALANCE_MODE);

        last_target_ball_pos = target_ball_pos;
    }


    // 任务
    if (Task_Mode == TASK_3)
    {
        if (flag_move)
        {
            PID_Pos.Set_Target(236.0f);
            target_ball_pos = 236.0f;
            Set_PID_Mode(START_MODE);
            vTaskDelay(300);
            Set_PID_Mode(BALANCE_MODE);
            vTaskDelay(1000);
            PID_Pos.Set_Target(390.0f);
            target_ball_pos = 390.0f;
            vTaskDelay(3500);

            flag_move = 0;
        }
    }
}

//========================================================================
//========================== 以下是平衡球控制相关 ===========================
//========================================================================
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
    switch (PID_Mode)
    {
    case START_MODE:
        {
            PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.2f, 0.005f, 5.0f);
            PID_Pos.Init(1.5f, 0.0f, 0.007f, 0.0f, 100.0f, 100.0f, 0.005f, 0.0f);
            break;
        }
    case BALANCE_MODE:
        {
            PID_Speed.Init(-0.003f, 0.0f, -0.0001f, 0.0f, 0.0f, 0.2f, 0.005f, 5.0f);
            PID_Pos.Init(1.5f, 0.2f, 0.1f, 0.0f, 30.0f, 120.0f, 0.005f, 0.0f);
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
    const float alpha = 0.3f;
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

    // 底盘加速度补偿
    float chassis_acc = Car.td_planner.Get_Out_Vel();

    // 静摩擦前馈补偿
    float friction_ff_angle = 0.0f;
    float pos_err = target_ball_pos - current_ball_pos;
    float abs_err = fabsf(pos_err);

    const float DEAD_ZONE = 2.0f; // 死区
    const float TAPER_ZONE = 40.0f; // 衰减边界
    const float STOP_VEL = 20.0f;
    const float K_STATIC_FF = 0.1f;

    // 死区之外 + 速度变慢
    if (abs_err > DEAD_ZONE && fabsf(current_ball_vel) < STOP_VEL)
    {
        float direction = (pos_err > 0.0f) ? -1.0f : 1.0f;

        float scaling = 1.0f;
        if (abs_err < TAPER_ZONE)
        {
            scaling = (abs_err - DEAD_ZONE) / (TAPER_ZONE - DEAD_ZONE);
        }
        friction_ff_angle = direction * K_STATIC_FF * scaling;
    }

    // PID + 加速度前馈 + 静摩擦前馈
    motor_dm.Set_Control_Angle(PID_Speed.Get_Out() + 0.007f * chassis_acc + friction_ff_angle);
}

void Class_Ball_Balance::TIM_1ms_PeriodElapsedCallback()
{
    motor_dm.TIM_Send_PeriodElapsedCallback();
}
