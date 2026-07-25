#include "usart_communication.h"

typedef struct
{
    uint8_t buf[10];
    uint8_t cnt;
} UART7_Frame_t;

static UART7_Frame_t uart7_frame = {0};

void GYRO_UART7_Parse(uint8_t* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        if (uart7_frame.cnt == 0)
        {
            if (byte == 0x5A)
            {
                uart7_frame.buf[0] = byte;
                uart7_frame.cnt = 1;
            }
            continue;
        }
        if (uart7_frame.cnt == 5)
        {
            if (byte == 0x5A)
            {
                uart7_frame.buf[5] = byte;
                uart7_frame.cnt = 6;
            }
            continue;
        }

        uart7_frame.buf[uart7_frame.cnt++] = byte;

        if (uart7_frame.cnt == 10)
        {
            get_gyro_data(uart7_frame.buf, 10);
            uart7_frame.cnt = 0;
        }

        if (uart7_frame.cnt > 10)
            uart7_frame.cnt = 0;
    }
}

void get_gyro_data(uint8_t* buffer, uint8_t length)
{
    if (length != 10) return;
    if (buffer[0] == 0x5A && buffer[5] == 0x5A)
    {
        if (buffer[4] == (uint8_t)(0x5A + buffer[1] + buffer[2] + buffer[3]) &&
            buffer[9] == (uint8_t)(0x5A + buffer[6] + buffer[7] + buffer[8]))
        {
            gyro_omega_yaw = (float)((uint16_t)buffer[3] << 8 | buffer[2]) / 32768.0f * 2000.0f;
            gyro_angle_yaw = (float)((uint16_t)buffer[8] << 8 | buffer[7]) / 32768.0f * 180.0f;
        }
    }
}
