/**
 * 机械臂三次多项式规划
 */
#include "alg_CubicPlanner.h"

/**
 * @brief 清除规划数据
 */
void Class_CubicPlanner::CubicPlanner_Reset(float Current_Pos)
{
    // 真实值赋给当前值
    Start_Pos = Current_Pos;
    End_Pos = Current_Pos;
    Out_Pos = Current_Pos;
}

/**
 * @brief 计算三次多项式系数
 */
void Class_CubicPlanner::CubicPlanner_Calculate()
{
    // 安全防护，防止时间过短
    if (Total_T < 0.1f)
    {
        Total_T = 0.1f;
    }

    // 计算位置差
    float delta_pos = End_Pos - Start_Pos;

    // 提前算出T²和T³
    float T2 = Total_T * Total_T;
    float T3 = T2 * Total_T;

    // 计算三次多项式系数
    a0 = Start_Pos;
    a1 = Start_Vel;
    a2 = (3.0f * delta_pos / T2) - (2.0f * Start_Vel / Total_T) - (End_Vel / Total_T);
    a3 = (-2.0f * delta_pos / T3) + ((Start_Vel + End_Vel) / T2);

    // 重置秒表
    Current_T = 0.0f;
}

/**
 * @brief 动态打断并更新目标（控制时间）
 * @param Target_Pos 目标位置（单位：自定义）
 * @param Target_Vel 目标速度（单位：自定义/s）
 * @param T  运动规划时间（单位：s）
 */
void Class_CubicPlanner::Set_Target_t(float Target_Pos, float Target_Vel, float T)
{
    if (Math_Abs(Target_Pos - End_Pos) > ARRIVED_DISTANCE)
    {
        // 当前瞬间作为新的起点
        Start_Pos = Out_Pos;
        Start_Vel = Out_Vel;

        // 存入新的终点和时间
        End_Pos = Target_Pos;
        End_Vel = Target_Vel;
        Total_T = T;

        CubicPlanner_Calculate();
    }
}

/**
 * @brief 动态打断并更新目标（控制平均速度）
 * @param Target_Pos 目标位置（单位：自定义）
 * @param Target_Vel 目标速度（单位：自定义/s）
 * @param Ave_Speed 平均速度（单位：自定义/s)
 */
void Class_CubicPlanner::Set_Target_v(float Target_Pos, float Target_Vel, float Ave_Speed)
{
    // 确保传入为正数
    Ave_Speed = Math_Abs(Ave_Speed);
    if (Ave_Speed < 0.001f)
    {
        Ave_Speed = 0.001f;
    }

    float T = Math_Abs(Target_Pos - Out_Pos) / Ave_Speed;
    Set_Target_t(Target_Pos, Target_Vel, T);
}

/**
 * @brief 实时插补计算
 * @param dT 中断回调周期
 */
void Class_CubicPlanner::TIM_CubicPlanner_PeriodElapsedCallback(float dT)
{
    // 时间更新
    Current_T += dT;

    if (Current_T <= Total_T)
    {
        // 提前算出T²和T³
        float T2 = Current_T * Current_T;
        float T3 = T2 * Current_T;

        Out_Pos = a0 + a1 * Current_T + a2 * T2 + a3 * T3;
        Out_Vel = a1 + 2.0f * a2 * Current_T + 3.0f * a3 * T2;
        Out_Acc = 2.0f * a2 + 6.0f * a3 * Current_T;

        is_active = true;
    }
    else
    {
        is_active = false;
    }
}
