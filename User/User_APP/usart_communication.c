#include "usart_communication.h"

//========================================================================
//================================ 陀螺仪 ================================
//========================================================================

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
            else uart7_frame.cnt = 0;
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

//========================================================================
//============================= 板间射频通信 ==============================
//========================================================================

typedef struct
{
    uint8_t buf[100];
    uint8_t cnt;
} UART10_Frame_t;

static UART10_Frame_t uart10_frame = {0};

// 存活检测
volatile TickType_t last_rx_tick = 0;

void IR_UART10_Parse(uint8_t* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        // 寻找帧头
        if (uart10_frame.cnt == 0)
        {
            if (byte == '$')
            {
                uart10_frame.buf[0] = byte;
                uart10_frame.cnt = 1;
            }
            continue;
        }

        if (uart10_frame.cnt > 0)
        {
            if (uart10_frame.cnt >= sizeof(uart10_frame.buf) - 1)
            {
                uart10_frame.cnt = 0; // 缓存爆了 直接丢弃
                continue;
            }

            uart10_frame.buf[uart10_frame.cnt++] = byte;

            // 寻找帧尾
            if (byte == '#')
            {
                uart10_frame.buf[uart10_frame.cnt] = '\0';
                get_IR_data(uart10_frame.buf);
                uart10_frame.cnt = 0;
            }
        }
    }
}

void get_IR_data(uint8_t* buffer)
{
    // 校验数据类型
    if (strncmp(buffer, "$A,", 3) != 0)
    {
        return;
    }

    // 临时数组
    uint16_t temp_values[8] = {0};
    uint8_t is_valid_frame = 1; // 整帧合法标志位
    const char* ptr = buffer + 3;

    for (int i = 0; i < 8; i++)
    {
        // 冒号检验
        char key[4] = {'x', (char)('1' + i), ':', '\0'};
        ptr = strstr(ptr, key);
        if (ptr == NULL)
        {
            is_valid_frame = 0;
            break;
        }

        ptr += 3; // 跳过冒号

        // 字符检验
        if (*ptr < '0' || *ptr > '9')
        {
            is_valid_frame = 0;
            break;
        }

        int raw_val = atoi(ptr);

        // 范围检验
        if (raw_val < 0 || raw_val > 4100)
        {
            is_valid_frame = 0;
            break;
        }

        // 存入临时数组
        temp_values[i] = (uint16_t)raw_val;
    }
    if (is_valid_frame)
    {
        for (int i = 0; i < 8; i++)
        {
            cpp_Get_IR_Analog_Value(i, 4096 - temp_values[i]);
        }

        // 喂狗
        if (osKernelGetState() == osKernelRunning)
        {
            last_rx_tick = xTaskGetTickCountFromISR();
        }
    }
}

void IR_Alive_PeriodElapsedCallback()
{
    if (last_rx_tick == 0 || xTaskGetTickCount() - last_rx_tick > pdMS_TO_TICKS(100))
    {
        UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10);
    }
}
