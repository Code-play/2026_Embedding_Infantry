#ifndef UART_RECEIVE_H
#define UART_RECEIVE_H

#include "main.h"
#include "bsp_uart.h"
#include "struct_typedef.h"

#define UART_REFEREE USART10
#define UART_REMOTE_CONTROL USART1
#define UART_BOARD UART7

class Uart_receive{
public:

UART_Struct referee_receive;
UART_Struct remote_control;
UART_Struct board_contact;
void init(UART_Struct *obj,UART_HandleTypeDef *huart, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function);

};

#endif