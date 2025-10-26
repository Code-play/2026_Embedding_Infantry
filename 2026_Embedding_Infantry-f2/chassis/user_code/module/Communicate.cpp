#include "Communicate.h"

//接收中断调试标志
uint32_t aaa = 0;
uint32_t callback_count = 0;
uint32_t yyyhh = 0;

Can_receive can_receive;
Board board;
VT13 vt13;
//Referee referee;
Communicate communicate;


void Communicate::init()
{
    can_receive.init();
    board.init();	
	//referee.init(&huart6, referee.Rx_Buffer, REFEREE_RX_BUFFER_SIZE);
	vt13.init(VT13_UART, vt13.Rx_Buffer, VT13_RX_BUFFER_SIZE);
}

void Communicate::run()
{

}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    
    if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
		if(hfdcan == &hfdcan1)
		{
			fdcan1_rx_callback();
		}
		if(hfdcan == &hfdcan2)
		{
			fdcan2_rx_callback();
		}
		if(hfdcan == &hfdcan3)
		{
			fdcan3_rx_callback();
		}
	}
}




uint8_t rx_data1[8] = {0};
uint32_t id1;
void fdcan1_rx_callback(void)
{
	id1=fdcanx_receive(&hfdcan1, rx_data1);
	switch (id1)
	{
	case CAN_MOTIVE_FR_MOTOR_ID:
		can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[0],rx_data1);
		break;
	case CAN_MOTIVE_FL_MOTOR_ID:
		can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[1],rx_data1);
		break;
    case CAN_MOTIVE_BL_MOTOR_ID:
		can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[2],rx_data1);
		break;
    case CAN_MOTIVE_BR_MOTOR_ID:
		can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[3],rx_data1);
		break;
	default:
		break;
	}
	
}
uint8_t rx_data2[8] = {0};
uint32_t id2;
void fdcan2_rx_callback(void)
{
	id2=fdcanx_receive(&hfdcan2, rx_data2);
	switch (id2)
	{
	case 0X201:
		
		break;
	case 0X202:
		
		break;
	default:
		break;
	}
	
}
uint8_t rx_data3[8] = {0};
uint32_t id3;
void fdcan3_rx_callback(void)
{
	id3=fdcanx_receive(&hfdcan3, rx_data3);
	switch (id3)
	{
	case 0X203:
		
		break;
	
	default:
		break;
	}
	
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	
	callback_count++;
	//选择回调函数
	// if (huart->Instance == UART_REFEREE)
	// {
	// 	//referee.unpack();
	// 	//HAL_UARTEx_ReceiveToIdle_DMA(huart, referee.Rx_Buffer, referee.Rx_Buffer_Size);
	// }
	//  if (huart->Instance == UART_DT7)
	//  {
	// 	//dt7.unpack();
	// 	//HAL_UARTEx_ReceiveToIdle_DMA(huart, dt7.Rx_Buffer , dt7.Rx_Buffer_Size);
	//  }
		
	if (huart->Instance == UART_BOARD)
	{	
		yyyhh++;

		board.unpack();
		//__HAL_UART_CLEAR_IDLEFLAG(huart);
		HAL_UARTEx_ReceiveToIdle_DMA(BOARD_UART, board.Rx_Buffer, DOWN_BOARD_RX_BUFFER_SIZE);
		//__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);	// 禁用半传输中断
		
		
	}
 
	if (huart->Instance == UART_VT13)
	{
		aaa++;
		
		vt13.unpack();
		HAL_UARTEx_ReceiveToIdle_IT(VT13_UART, vt13.Rx_Buffer, vt13.Rx_Buffer_Size);
	}
}
	
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	HAL_UARTEx_ReceiveToIdle_DMA(BOARD_UART, board.Rx_Buffer, UP_BOARD_RX_BUFFER_SIZE);
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);	// 禁用半传输中断
}

