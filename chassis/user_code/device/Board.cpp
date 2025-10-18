#include "Board.h"

uint8_t Board_Rx_Buffer[DOWN_BOARD_RX_BUFFER_SIZE];
uint8_t Board_Tx_Buffer[DOWN_BOARD_TX_BUFFER_SIZE];
void Board::init(UART_HandleTypeDef *huart,uint8_t *Rx_buf,uint16_t Rx_buf_size){
    this->Rx_Buffer = Rx_buf;
    this->Rx_Buffer_Size = Rx_buf_size;
    UART_Init(huart, this->Rx_Buffer, this->Rx_Buffer_Size);
}

void Board::send()
{
    
    UART_Send_Data(BOARD_UART, Board_Tx_Buffer, DOWN_BOARD_TX_BUFFER_SIZE);
}

void Board::unpack()
{

}





