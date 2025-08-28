#include "communicate.h"
#include "main.h"


Can_receive can_receive;
DT7 dt7;

Communicate communicate;


void Communicate::init(){
    can_receive.init();
	dt7.init(DT7_UART,DT7_Rx_Buffer,DT7_RX_BUFFER_SIZE);
 
}

void Communicate::run(){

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


#ifdef __cplusplus
extern "C" {

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{

	if(huart->Instance == UART5)
	{
		 WS2812_Ctrl(1,88,1);
	}
}


}
#endif
	// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
	// {


	// 	//选择回调函数
	// 	if (huart->Instance == UART_REFEREE)
	// 	{
	// 		// uart_receive.referee_receive.Callback_Function(uart_receive.referee_receive.Rx_Buffer);
	// 		// HAL_UARTEx_ReceiveToIdle_IT(huart, uart_receive.referee_receive.Rx_Buffer, uart_receive.referee_receive.Rx_Buffer_Size);
	// 	}
	// 	else if (huart->Instance == UART_DT7)
	// 	{
	// 		dt7.unpack();
	// 		HAL_UARTEx_ReceiveToIdle_DMA(huart, dt7.Rx_Buffer , dt7.Rx_Buffer_Size);
	// 	}
	// 	else if (huart->Instance == UART_BOARD)
	// 	{
	// 		// uart_receive.board_contact.Callback_Function(uart_receive.board_contact.Rx_Buffer);
	// 		// HAL_UARTEx_ReceiveToIdle_IT(huart, uart_receive.board_contact.Rx_Buffer, uart_receive.board_contact.Rx_Buffer_Size);
	// 	}
	// 	else if (huart->Instance == UART_VT13)
	// 	{
	// 	// 	uart_receive.VT13_receive.Callback_Function(uart_receive.VT13_receive.Rx_Buffer);
	// 	// 	HAL_UARTEx_ReceiveToIdle_IT(huart, uart_receive.remote_control.Rx_Buffer, uart_receive.remote_control.Rx_Buffer_Size);
			
	// 	}
	// }