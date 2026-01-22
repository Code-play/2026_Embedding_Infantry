#ifndef SERIALPLOT_H
#define SERIALPLOT_H

#include "main.h"
#include "bsp_uart.h"

#define UART_SERIALPLOT USART10
#define SERIALPLOT_UART (&huart10)

#define CH_COUNT 2 

typedef struct {
    float fdata[CH_COUNT];      // 存放要发送的浮点数
    unsigned char tail[4];      // 存放固定的帧尾
} Vofa_Frame_t;

class Serialplot {
public:
    void init(UART_HandleTypeDef *huart);
    void send(float* (&a), float* (&b));
    Vofa_Frame_t vofa_frame;
};

#endif