#include "bsp_uart.h"
uint16_t zz = 0;

void UART_Init(UART_HandleTypeDef *huart, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size)
{
    
    
    // 添加参数检查
    if(huart == NULL) {
        zz = 100;  // UART句柄为空
        return;
    }
    
    if(Rx_Buffer == NULL) {
        zz = 101;  // 接收缓冲区为空
        return;
    }
    
    if(Rx_Buffer_Size == 0) {
        zz = 102;  // 缓冲区大小为0
        return;
    }
    
    // 检查UART状态
    if(huart->gState != HAL_UART_STATE_READY) {
        zz = 103;  // UART全局状态不正确
        return;
    }
    
    if(huart->RxState != HAL_UART_STATE_READY) {
        zz = 104;  // UART接收状态不正确
        return;
    }
    
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_IT(huart, Rx_Buffer, Rx_Buffer_Size);
    
    // 检查函数返回值
    /*if(result != HAL_OK) {
        zz = 16;
        if(result == HAL_BUSY) {
            zz = 32;  // 忙状态
        } else if(result == HAL_ERROR) {
            zz = 48;  // 错误状态
        }
    }*/
}

void UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    if(huart != NULL && Data != NULL && Length > 0) {
        HAL_UART_Transmit_DMA(huart, Data, Length);
    }
}