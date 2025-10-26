#include "bsp_uart.h"
#include "Board.h"
extern Board board;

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
    // if(huart->gState != HAL_UART_STATE_READY) {
    //     // 尝试重置UART状态
    //     __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF);
    //     huart->gState = HAL_UART_STATE_READY;
    // }
    
    // if(huart->RxState != HAL_UART_STATE_READY) {
    //     // 尝试重置接收状态
    //     huart->RxState = HAL_UART_STATE_READY;
    // }
    
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(huart, Rx_Buffer, Rx_Buffer_Size);
    
    // 检查函数返回值
//     if(result != HAL_OK) {
//         zz = 16;
//         if(result == HAL_BUSY) {
//             zz = 32;  // 忙状态
//         } else if(result == HAL_ERROR) {
//             zz = 48;  // 错误状态

//             if(huart->ErrorCode != HAL_UART_ERROR_NONE) {
//                 zz = 200 + huart->ErrorCode;  // 返回具体错误代码
                
//                 // 特别处理ORE错误
//                 if(huart->ErrorCode & HAL_UART_ERROR_ORE) {
//                     // 清除ORE错误标志
//                     __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF);
//                     // 尝试重新启动DMA接收
//                     HAL_UARTEx_ReceiveToIdle_DMA(huart, Rx_Buffer, Rx_Buffer_Size);
//                 }
//             }
//         }
//     }
 }

void UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    if(huart != NULL && Data != NULL && Length > 0) {
        HAL_UART_Transmit_IT(huart, Data, Length);
    }
}