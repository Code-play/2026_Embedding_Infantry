#ifndef UART_RECEIVE_H
#define UART_RECEIVE_H

#include "main.h"
#include "bsp_uart.h"
#include "struct_typedef.h"



#define VT13_Rx_Data_Size 256
#define BOARD_Rx_Data_Size 256
#define DT7_Rx_Data_Size 256
#define REFEREE_Rx_Data_Size 256

class Uart_receive{
public:

uint8_t *referee_Rx_Data;
uint8_t *DT7_Rx_Data;
uint8_t *VT13_Rx_Data;
uint8_t *board_Rx_Data;

uint16_t referee_rx_data_Size;
uint16_t DT7_rx_data_Size;
uint16_t VT13_rx_data_Size;
uint16_t board_rx_data_Size;

UART_Struct referee_receive;
UART_Struct DT7_receive;
UART_Struct VT13_receive;
UART_Struct board_contact;

void init(void (*Callback_Function)(uint8_t *Buffer));


};

#endif