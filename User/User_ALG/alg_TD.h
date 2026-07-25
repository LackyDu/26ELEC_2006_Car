#ifndef __ALG_TD_H
#define __ALG_TD_H

#include "drv_math.h"

// 符号函数
#define Math_Sign(x) (((x) > 0.0f) ? 1.0f : (((x) < 0.0f) ? -1.0f : 0.0f))

class Class_TD
{
public:
    float Out_Pos; // 平滑后的位置输出 (x1)
    float Out_Vel; // 平滑后的速度输出 (x2)
    float Out_Acc; // 当前的加速度输出 (控制量)
    bool is_active;

    void TD_Reset(float Current_Pos);
    void Init(float Set_r, float Set_h0);
    void Set_Target(float Target);
    void TIM_TD_PeriodElapsedCallback(float dT);
    inline float Get_Out_Pos();
    inline float Get_Out_Vel();
    inline float Get_Out_Acc();
    inline bool Is_active();

private:
    float Target_Pos; // 目标位置
    float r; // 快速因子（决定跟踪速度的上限）
    float h0; // 滤波因子（通常略大于或等于控制周期 dT）

    // 离散最速控制函数 fhan
    float fhan(float v1, float v2, float r, float h);
};

inline float Class_TD::Get_Out_Pos()
{
    return Out_Pos;
}

inline float Class_TD::Get_Out_Vel()
{
    return Out_Vel;
}

inline float Class_TD::Get_Out_Acc()
{
    return Out_Acc;
}

inline bool Class_TD::Is_active()
{
    return is_active;
}

#endif
