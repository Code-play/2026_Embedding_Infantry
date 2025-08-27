#ifndef DRV_UART_H
#define DRV_UART_H
#include "usart.h"


typedef void (*UART_Call_Back)(uint8_t *Buffer);


typedef struct 
{
    UART_HandleTypeDef *UART_Handler;
    uint8_t *Rx_Buffer;
    uint16_t Rx_Buffer_Size;
    UART_Call_Back Callback_Function;
}UART_Struct;



extern UART_Struct UART1_Manage_Object;
extern UART_Struct UART7_Manage_Object;
extern UART_Struct UART10_Manage_Object;

extern uint8_t UART1_Tx_Data[];
extern uint8_t UART7_Tx_Data[];
extern uint8_t UART10_Tx_Data[];


void uart_bsp_init(UART_Struct *uart_obj, UART_HandleTypeDef *huart, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function);

uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length);

void TIM_UART_PeriodElapsedCallback();

#endif


