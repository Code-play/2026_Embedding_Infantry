#include "communicate.h"
#include "main.h"
// #include "string.h"
// #include "bsp_usart.h"

// #ifdef __cplusplus
// extern "C"
// {
// #endif

// #include "CRC8_CRC16.h"
// #include "fifo.h"

// #ifdef __cplusplus
// }
// #endif

// #include "Chassis.h"





// Remote_control remote_control;
Can_receive can_receive;
// Referee referee;
// Super_Cap super_cap;

Communicate communicate;


void Communicate::init(){
    //remote_control.init();
    can_receive.init();
    //referee.init();
    //super_cap.init();
}

void Communicate::run(){
    // referee.unpack();
    // referee.determine_ID();
		
    // uint16_t temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat;
    // uint8_t temp_color, temp_robot_id,temp_game_progress,temp_chassis_behaviour_mode,level;
    // fp32 temp_bullet_speed;
    // temp_chassis_behaviour_mode = chassis.chassis_behaviour_mode;
    // referee.get_shooter(temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat,temp_bullet_speed);
    // referee.get_id_board(temp_color,temp_robot_id,temp_game_progress,level);
    // can_receive.send_shooter_info(temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat,temp_bullet_speed);
    // can_receive.send_id_borad_info(temp_color,temp_robot_id,temp_game_progress,temp_chassis_behaviour_mode,level);

    // super_cap.ready(can_receive.super_cap_is_ready);
	// 	if(super_cap.super_cap_is_ready==0xFF&&referee.game_state.game_progress!=0x00)
	// 	{
	// 				super_cap.Expected_Power=referee.robot_state.chassis_power_limit-5;
	// 				super_cap.run();
	// 				super_cap.super_cap_trigger=1;
	// 	}
	// super_cap.feedback(can_receive.super_cap_receive);
	//ui_update_g_Ungroup();																																																																				



    //cap.cap_read_data(can_receive.cap_receive.input_vot, can_receive.cap_receive.cap_vot, can_receive.cap_receive.input_current,can_receive.cap_receive.target_power);
}

// TODO 设备检测未更新
/**
************************************************************************
* @brief:      	HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
* @param:       hfdcan；FDCAN句柄
* @param:       RxFifo0ITs：中断标志位
* @retval:     	void
* @details:    	HAL库的FDCAN中断回调函数
************************************************************************
**/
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

/**
************************************************************************
* @brief:      	fdcan_rx_callback(void)
* @param:       void
* @retval:     	void
* @details:    	供用户调用的接收弱函数
************************************************************************
**/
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
