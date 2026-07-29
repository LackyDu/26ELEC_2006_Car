#ifndef _DVC_IR_LINE_TRACKING_H
#define _DVC_IR_LINE_TRACKING_H

#include <string.h>
#include "stm32h7xx_hal.h"
#include "usart.h"

class Class_IR_Line_Tracking
{
public:
    uint8_t Digital[8];
    const float weights[8] = {6.6f, 4.4f, 2.4f, 0.6f, -0.6f, -2.4f, -4.4f, -6.6f};
    float LineOffset;

    void Init();
    void TIM_5ms_PeriodElapsedCallback();
    inline float Get_LineOffset();
};

inline float Class_IR_Line_Tracking::Get_LineOffset()
{
    return LineOffset;
}


#endif
