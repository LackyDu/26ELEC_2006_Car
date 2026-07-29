#ifndef _DVC_IR_LINE_TRACKING_H
#define _DVC_IR_LINE_TRACKING_H

#include <string.h>
#include "stm32h7xx_hal.h"
#include "usart.h"


class Class_IR_Line_Tracking
{
public:
    uint16_t Calibrated_white[8] = {3860, 3903, 3904, 3904, 3908, 3907, 3905, 3865}; // 白校准基准值
    uint16_t Calibrated_black[8] = {992, 1550, 1363, 1446, 1620, 1452, 1393, 1005}; // 黑校准基准值
    uint16_t Analog_value[8]; // 原始模拟量
    float Normal_value[8]; // 归一化模拟量
    uint8_t Digital[8]; // 数字量输出

    void Grayscale_Sensor_Init();
    void TIM_PeriodElapsedCallback();
    void Calculate_LineOffset();
    void Update_Calibrated_white();
    void Update_Calibrated_black();
    inline float Get_LineOffset();

private:
    void convertAnalogToDigital();
    void normalizeAnalogValues();

    const int8_t weights[8] = {10, 6, 3, 1, -1, -3, -6, -10}; // 定义权值
    uint16_t Gray_white[8]; // 白平衡灰度值
    uint16_t Gray_black[8]; // 黑平衡灰度值
    float Normal_factor[8]; // 归一化系数
    float LineOffset; // 计算偏移量
    uint8_t Time_out; // 超时标志
};

inline float Class_IR_Line_Tracking::Get_LineOffset()
{
    return LineOffset;
}


#endif
