#include "drv_delay.h"

/**
 * @brief  初始化 DWT 周期计数器
 * @note   必须在调用 system_delay_us 之前调用一次
 */
void DWT_Delay_Init()
{
    // 取消 DWT 寄存器的写保护
    DWT->LAR = 0xC5ACCE55;

    // 使能 CoreDebug 的 TRCENA
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    // 清零周期计数器
    DWT->CYCCNT = 0;

    // 开启 DWT 周期计数器
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief  精准微秒级延时函数
 * @param  us: 需要延时的微秒数
 */
void system_delay_us(uint32_t us)
{
    // 记录进入时的 CPU 时钟节拍
    uint32_t start_tick = DWT->CYCCNT;

    // 计算需要等待的节拍数
    uint32_t delay_ticks = (SystemCoreClock / 1000000) * us;

    // 死等直到达到目标节拍数
    while ((DWT->CYCCNT - start_tick) < delay_ticks)
    {
    }
}
