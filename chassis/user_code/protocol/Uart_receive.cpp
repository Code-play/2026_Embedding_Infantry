#include "Uart_receive.h"

void Uart_receive::init(UART_Struct *obj, UART_HandleTypeDef *huart, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function)
{
    uart_bsp_init(obj, huart, Rx_Buffer, Rx_Buffer_Size, Callback_Function);
}
