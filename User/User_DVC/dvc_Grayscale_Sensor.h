#ifndef _DVC_GRAYSCALE_SENSOR_H
#define _DVC_GRAYSCALE_SENSOR_H

#include <string.h>
#include "adc.h"
#include "stm32h7xx_hal.h"
#include "drv_delay.h"

/************************* 根据单片机自行选择 **************************/
// 输出结果方向，与预期方向不同选1
#define Direction 1

/*************************** 硬件抽象层配置 ****************************/
// GPIO地址切换宏定义
#define Switch_Address_0(i) ((i)?(HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13,GPIO_PIN_SET)) : (HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13,GPIO_PIN_RESET)))// 地址位0控制



#define Switch_Address_1(i) ((i)?(HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,GPIO_PIN_SET)) : (HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,GPIO_PIN_RESET)))// 地址位1控制



#define Switch_Address_2(i) ((i)?(HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2,GPIO_PIN_SET)) : (HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2,GPIO_PIN_RESET)))// 地址位2控制



/*******************************头文件**********************************/
class Class_Grayscale_Sensor
{
public:
    uint16_t Calibrated_white[8] = {920, 1020, 920, 940, 1200, 1160, 960, 1150}; // 白校准基准值
    uint16_t Calibrated_black[8] = {230, 230, 240, 240, 250, 250, 240, 240}; // 黑校准基准值
    uint32_t Analog_value[8]; // 原始模拟量
    float Normal_value[8]; // 归一化模拟量
    uint8_t Digital[8]; // 数字量输出

    void Grayscale_Sensor_Init();
    void TIM_PeriodElapsedCallback();
    void Calculate_LineOffset();
    void Update_Calibrated_white();
    void Update_Calibrated_black();
    inline float Get_LineOffset();

private:
    uint16_t Get_ADCValue();
    void Get_Analog_value();
    void convertAnalogToDigital();
    void normalizeAnalogValues();

    const int8_t weights[8] = {10, 6, 3, 1, -1, -3, -6, -10}; // 定义权值
    uint16_t Gray_white[8]; // 白平衡灰度值
    uint16_t Gray_black[8]; // 黑平衡灰度值
    float Normal_factor[8]; // 归一化系数
    float LineOffset; // 计算偏移量
    uint8_t Time_out; // 超时标志
};

inline float Class_Grayscale_Sensor::Get_LineOffset()
{
    return LineOffset;
}


#endif
