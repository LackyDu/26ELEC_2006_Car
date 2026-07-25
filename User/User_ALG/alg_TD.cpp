/**
 * 最速离散微分跟踪器 (TD)
 */
#include "alg_TD.h"

/**
 * @brief 最速离散控制核心算法 (Han Jingqing fhan)
 * @param v1 位置误差 (x1 - v)
 * @param v2 当前速度 (x2)
 * @param r  快速因子 (决定过渡过程快慢)
 * @param h  滤波步长 (决定滤波效果)
 * @return   计算出的最速控制加速度
 */
float Class_TD::fhan(float v1, float v2, float r, float h)
{
    float d = r * h * h;
    float a0 = h * v2;
    float y = v1 + a0;

    float temp = d * (d + 8.0f * fabsf(y));
    if (temp < 0.0f) temp = 0.0f;
    float a1 = sqrtf(temp);

    float a2 = a0 + Math_Sign(y) * (a1 - d) / 2.0f;

    float sy = (Math_Sign(y + d) - Math_Sign(y - d)) / 2.0f;
    float a = (a0 + y) * sy + a2 * (1.0f - sy);

    float sa = (Math_Sign(a + d) - Math_Sign(a - d)) / 2.0f;

    return -r * (a / d) * sa - r * Math_Sign(a) * (1.0f - sa);
}

/**
 * @brief 清除 TD 数据，防止上电或切换状态时发生阶跃
 * @param Current_Pos 当前实际位置
 */
void Class_TD::TD_Reset(float Current_Pos)
{
    Target_Pos = Current_Pos;
    Out_Pos = Current_Pos;
    Out_Vel = 0.0f;
    Out_Acc = 0.0f;
    is_active = false;
}

/**
 * @brief 设置 TD 参数
 * @param Set_r  快速因子（越大跟踪越快，过大容易震荡）
 * @param Set_h0 滤波因子（通常设为定时器周期 dT，或者略大于 dT 增强滤波）
 */
void Class_TD::Init(float _r, float _h0)
{
    if (_r > 0.0f) r = _r;
    if (_h0 > 0.0f) h0 = _h0;
}

/**
 * @brief 动态更新目标位置
 * @param Target 绝对目标位置
 */
void Class_TD::Set_Target(float Target)
{
    Target_Pos = Target;
    is_active = true; // 只要有目标就开始运算
}

/**
 * @brief 实时离散积分运算 (放入定时器中断)
 * @param dT 中断回调周期 (单位：s)
 */
void Class_TD::TIM_TD_PeriodElapsedCallback(float dT)
{
    if (!is_active) return;

    // 1. 计算最速控制量（加速度）
    // 输入的位置误差 = 当前规划位置 - 目标位置
    Out_Acc = fhan(Out_Pos - Target_Pos, Out_Vel, r, h0);

    // 2. 离散欧拉积分更新状态
    Out_Pos += Out_Vel * dT;
    Out_Vel += Out_Acc * dT;

    // 3. 稳态判断
    if (fabsf(Out_Pos - Target_Pos) < 0.01f && fabsf(Out_Vel) < 0.01f)
    {
        Out_Pos = Target_Pos; // 消除最后一点浮点误差
        Out_Vel = 0.0f;
        is_active = false;
    }
}