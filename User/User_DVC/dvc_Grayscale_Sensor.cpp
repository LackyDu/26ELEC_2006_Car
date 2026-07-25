#include "dvc_Grayscale_Sensor.h"

/* 函数功能：获取单次ADC采样值 */
uint16_t Class_Grayscale_Sensor::Get_ADCValue()
{
    HAL_ADC_Start(&hadc1); //先开启ADC
    HAL_ADC_PollForConversion(&hadc1, 1);
    HAL_ADC_Stop(&hadc1);
    return HAL_ADC_GetValue(&hadc1);
}

/* 函数功能：采集8个通道的模拟值并进行均值滤波 */
void Class_Grayscale_Sensor::Get_Analog_value()
{
    uint8_t i, j;
    uint32_t Anolag = 0;

    // 遍历8个传感器通道（3位地址线组合）
    for (i = 0; i < 8; i++)
    {
        // 通过地址线组合切换传感器通道（注意取反逻辑）
        Switch_Address_0(!(i&0x01)); // 地址线0，对应bit0
        Switch_Address_1(!(i&0x02)); // 地址线1，对应bit1
        Switch_Address_2(!(i&0x04)); // 地址线2，对应bit2

        //延时等待地址线稳定
        system_delay_us(5);

        if (!Direction)Analog_value[i] = Get_ADCValue();
        else Analog_value[7 - i] = Get_ADCValue();
    }
}

/* 函数功能：将模拟值转换为数字信号（二值化处理）
   参数说明：
   adc_value - 原始ADC值数组
   Gray_white - 白色阈值数组
   Gray_black - 黑色阈值数组
   Digital - 输出的数字信号（按位表示） */
void Class_Grayscale_Sensor::convertAnalogToDigital()
{
    for (uint8_t i = 0; i < 8; i++)
    {
        if (Analog_value[i] > Gray_white[i])
        {
            Digital[i] = 1; // 超过白阈值置1（白色）
        }
        else if (Analog_value[i] < Gray_black[i])
        {
            Digital[i] = 0; // 低于黑阈值置0（黑色）
        }
        // 中间灰度值保持原有状态
    }
}

/* 函数功能：归一化ADC值到指定范围
   参数说明：
   adc_value - 原始ADC值数组
   Normal_factor - 归一化系数数组
   Calibrated_black - 校准黑值数组 */
void Class_Grayscale_Sensor::normalizeAnalogValues()
{
    for (uint8_t i = 0; i < 8; i++)
    {
        float Raw;
        // 减去黑电平后缩放
        if (Analog_value[i] <= Calibrated_black[i]) Raw = 0.0f;
        else Raw = (float)(Analog_value[i] - Calibrated_black[i]) * Normal_factor[i];

        // 带死区的缩放
        if (Raw < 5.0f) Normal_value[i] = 0.0f;
        else if (Raw > 95.0f) Normal_value[i] = 100.0f;
        else Normal_value[i] = (Raw - 5.0f) * (100.0f / (95.0f - 5.0f));

        // 限幅处理
        if (Normal_value[i] > 100.0f)
        {
            Normal_value[i] = 100.0f;
        }
    }
}

/* 函数功能：传感器初始化
   参数说明：
   Calibrated_white - 校准白值数组
   Calibrated_black - 校准黑值数组 */
void Class_Grayscale_Sensor::Grayscale_Sensor_Init()
{
    float Normal_Diff[8];
    unsigned short temp;

    for (uint8_t i = 0; i < 8; i++)
    {
        // 确保白值 > 黑值（必要时交换）
        if (Calibrated_black[i] >= Calibrated_white[i])
        {
            temp = Calibrated_white[i];
            Calibrated_white[i] = Calibrated_black[i];
            Calibrated_black[i] = temp;
        }

        // 计算灰度阈值（1:2和2:1分界点）
        Gray_white[i] = (Calibrated_white[i] * 2 + Calibrated_black[i]) / 3;
        Gray_black[i] = (Calibrated_white[i] + Calibrated_black[i] * 2) / 3;

        // 处理无效校准数据（全黑/全白/相等情况）
        if ((Calibrated_white[i] == 0 && Calibrated_black[i] == 0) ||
            (Calibrated_white[i] == Calibrated_black[i]))
        {
            Normal_factor[i] = 0.0f; // 无效通道
            continue;
        }

        // 计算归一化系数
        Normal_Diff[i] = (float)Calibrated_white[i] - (float)Calibrated_black[i];
        Normal_factor[i] = 100.0f / Normal_Diff[i];
    }
}

/* 函数功能：传感器主任务 */
void Class_Grayscale_Sensor::TIM_PeriodElapsedCallback()
{
    Get_Analog_value(); // 采集数据
    convertAnalogToDigital(); // 二值化处理
    normalizeAnalogValues(); // 归一化处理
    Calculate_LineOffset(); // 计算最终归一化值
}

void Class_Grayscale_Sensor::Calculate_LineOffset()
{
    float weighted_sum = 0; // 加权和
    float original_sum = 0; // 原始数据和

    // 计算加权和和原始数据和
    for (int i = 0; i < 8; i++)
    {
        //单个通道噪声切断
        if ((100.0f - Normal_value[i]) > 10.0f)
        {
            weighted_sum += (100.0f - Normal_value[i]) * (float)weights[i]; // 每个数据乘以对应权值
            original_sum += 100.0f - Normal_value[i]; // 累加原始数据
        }
    }

    // 总噪声切断
    if (original_sum > 20.0f)
    {
        // 一阶低通滤波
        static float filter_val = 0;
        float alpha = 0.3f; // 滤波系数：越小越稳但延迟越大。建议范围 0.2 - 0.4
        float raw_val = weighted_sum / original_sum;
        filter_val = (1.0f - alpha) * filter_val + alpha * raw_val;

        LineOffset = filter_val;
    }
}

void Class_Grayscale_Sensor::Update_Calibrated_white()
{
    for (uint8_t i = 0; i < 8; i++)
    {
        Calibrated_white[i] = Analog_value[i];
    }
    Grayscale_Sensor_Init();
}

void Class_Grayscale_Sensor::Update_Calibrated_black()
{
    for (uint8_t i = 0; i < 8; i++)
    {
        Calibrated_black[i] = Analog_value[i];
    }
    Grayscale_Sensor_Init();
}
