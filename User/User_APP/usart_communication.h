#ifndef _USART_COMMUNICATION_H
#define _USART_COMMUNICATION_H

#include "tsk_config_and_callback.h"
#include "cmsis_os.h"
#include "stdlib.h"
#include "UART_DMA_h7.h"
#include "string.h"

// 声明
extern float raw_vision_pos;
extern uint8_t flag_vision_receive;

// 接收视觉帧头帧尾
#define VISION_RX_HEADER 0xAA
#define VISION_RX_TAIL   0xBB

#ifdef __cplusplus
extern "C" {

#endif

void Vision_UART7_Parse(uint8_t* data, uint16_t len);
void get_vision_data(uint8_t* buffer, uint8_t length);
void IR_UART10_Parse(uint8_t* data, uint16_t len);
void get_IR_data(uint8_t* buffer);
void IR_Alive_PeriodElapsedCallback(void);

#ifdef __cplusplus
}
#endif

#endif
