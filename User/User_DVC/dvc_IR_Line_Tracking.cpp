#include "dvc_IR_Line_Tracking.h"

void Class_IR_Line_Tracking::Init()
{
    uint8_t buffer[8] = "$0,0,1#";
    HAL_UART_Transmit(&huart10, buffer, 8, 0xff);
}

// 传感器主任务
void Class_IR_Line_Tracking::TIM_5ms_PeriodElapsedCallback()
{
    float weighted_sum = 0; // 加权和
    float original_sum = 0; // 原始数据和

    // 计算加权和和原始数据和
    for (uint8_t i = 0; i < 8; i++)
    {
        weighted_sum += (float)(1 - Digital[i]) * weights[i]; // 每个数据乘以对应权值
        original_sum += (float)(1 - Digital[i]); // 累加原始数据
    }

    if (original_sum != 0)
    {
        // 一阶低通滤波
        static float filter_val = 0;
        float alpha = 0.3f; // 滤波系数：越小越稳但延迟越大。建议范围 0.2 - 0.4
        float raw_val = weighted_sum / original_sum;
        filter_val = (1.0f - alpha) * filter_val + alpha * raw_val;
        LineOffset = filter_val;
    }
}
