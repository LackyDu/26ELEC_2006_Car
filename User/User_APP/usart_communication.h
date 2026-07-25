#ifndef _USART_COMMUNICATION_H
#define _USART_COMMUNICATION_H

#include "tsk_config_and_callback.h"
#include "cmsis_os.h"
#include "UART_DMA_h7.h"
#include "string.h"

// 声明
extern float vision_pos_x, vision_pos_y;
extern uint8_t flag_vision_receive;
extern float gyro_omega_yaw, gyro_angle_yaw;
extern uint8_t test_rx;

// 接收视觉帧头帧尾
#define VISION_RX_HEADER 0xAA
#define VISION_RX_TAIL   0xBB

void GYRO_UART7_Parse(uint8_t* data, uint16_t len);
void Board_UART10_Parse(uint8_t* data, uint16_t len);
void get_gyro_data(uint8_t* buffer, uint8_t length);
void get_board_data(uint8_t* buffer, uint8_t length);
void Board_Alive_PeriodElapsedCallback();

#endif