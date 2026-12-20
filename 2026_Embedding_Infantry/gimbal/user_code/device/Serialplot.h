#ifndef SERIALPLOT_H
#define SERIALPLOT_H

#include <stdint.h>

#include "main.h"
#include "bsp_uart.h"

#define UART_SERIALPLOT USART2
#define SERIALPLOT_UART (&huart2)

#define SERIALPLOT_CH_COUNT 4U

typedef struct {
    float fdata[SERIALPLOT_CH_COUNT];      // 存放要发送的浮点数
    unsigned char tail[4];      // 存放固定的帧尾
} Vofa_Frame_t;

class Serialplot {
public:
    void init(UART_HandleTypeDef *huart);
    void send_gimbal_angle_frame();

private:
    float make_relative_time_seconds(uint32_t timestamp_us, uint32_t &base_timestamp_us, uint8_t &initialized_flag);
    void transmit_frame();

private:
    UART_HandleTypeDef *serialplot_uart;
    uint32_t sample_timestamp_base_us;
    uint32_t ready_timestamp_base_us;
    uint8_t sample_timestamp_initialized;
    uint8_t ready_timestamp_initialized;

public:
    Vofa_Frame_t vofa_frame;
};

#endif
