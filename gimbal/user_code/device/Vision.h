#ifndef VISION_H
#define VISION_H

#include "main.h"
#include "bsp_uart.h"
#include "ws2812.h"
#include "struct_typedef.h"


#define UART_VISION UART9



typedef struct
{
    //视觉数据
    fp32 x;
    fp32 y;
    fp32 z;
    fp32 yaw;
    uint8_t state; //0无目标 1有目标

} vision_data_t;


class Vision
{
public:
    vision_data_t vision_data;

    //数据接收
    uint8_t *Rx_Buffer;
    uint16_t Rx_Buffer_Size;
    
    void init(UART_HandleTypeDef *huart,uint8_t *Rx_buf,uint16_t Rx_buf_size);
    void send();
    void unpack();
   
};



#endif
