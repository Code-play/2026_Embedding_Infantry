#include "bsp_uart.h"





uint8_t UART1_Tx_Data[256];
uint8_t UART7_Tx_Data[256];
uint8_t UART10_Tx_Data[256];


void uart_bsp_init(UART_Struct *uart_obj, UART_HandleTypeDef *huart, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function)
{
    uart_obj->Rx_Buffer = Rx_Buffer;
    uart_obj->Rx_Buffer_Size = Rx_Buffer_Size;
    uart_obj->UART_Handler = huart;
    uart_obj->Callback_Function = Callback_Function;
    HAL_UARTEx_ReceiveToIdle_IT(huart, Rx_Buffer, Rx_Buffer_Size);
}


uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    return (HAL_UART_Transmit(huart, Data, Length,1000));
}



