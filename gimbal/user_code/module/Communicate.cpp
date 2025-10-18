#include "Communicate.h"



Can_receive can_receive;
VT13 vt13;
Communicate communicate;
Vision vision;
Board board;



void Communicate::init()
{
    can_receive.init();
    vt13.init(VT13_UART, vt13.Rx_Buffer, VT13_RX_BUFFER_SIZE);
    board.init(BOARD_UART, board.Rx_Buffer, DOWN_BOARD_RX_BUFFER_SIZE);	
}

void Communicate::run()
{
  	//板间通讯

	//视觉通讯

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
uint16_t id1;
void fdcan1_rx_callback(void)
{
	id1=fdcanx_receive(&hfdcan1, rx_data1);
	switch (id1)
	{
	// case CAN_MOTIVE_FR_MOTOR_ID:
	// 	can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[0],rx_data1);
	// 	break;
	// case CAN_MOTIVE_FL_MOTOR_ID:
	// 	can_receive.get_dji_motor_measure(&can_receive.chassis_motive_motor[1],rx_data1);
	// 	break;
	// default:
	// 	break;
	}
	//摩擦轮暂时不调试 
}
uint8_t rx_data2[8] = {0};
uint16_t id2;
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
uint16_t id3;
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
	
	
	if (huart->Instance == UART_VISION)
	{
		//vision.unpack();
		HAL_UARTEx_ReceiveToIdle_DMA(huart, vision.Rx_Buffer , vision.Rx_Buffer_Size);
	}
	else if (huart->Instance == UART_BOARD)
	{
		board.unpack();
		HAL_UARTEx_ReceiveToIdle_IT(huart, board.Rx_Buffer, board.Rx_Buffer_Size);
	}
	else if (huart->Instance == UART_VT13)
	{
		vt13.unpack();
		HAL_UARTEx_ReceiveToIdle_IT(huart, vt13.Rx_Buffer, vt13.Rx_Buffer_Size);
		
	}
}
