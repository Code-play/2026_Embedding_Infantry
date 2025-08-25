// #include "communicate.h"
// #include "main.h"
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


// #include "Remote_control.h"
// #include "Can_receive.h"
// #include "Referee.h"




// Remote_control remote_control;
// extern Can_receive can_receive;
// Referee referee;
// Super_Cap super_cap;
// int a=0;
// Communicate communicate;

// int ad=0;
// void Communicate::init()
// {

// // TODO 这里最好使用指针赋值,减少计算量,后续需修改
// #if CHASSIS_REMOTE_OPEN
//     ;
// #else
//     remote_control.init();
// #endif
//     can_receive.init();
//     referee.init();
//     super_cap.init();
// 		//ui_init_g_Ungroup();

// }

// void Communicate::run()
// {
//     referee.unpack();
//     referee.determine_ID();
		
//     uint16_t temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat;
//     uint8_t temp_color, temp_robot_id,temp_game_progress,temp_chassis_behaviour_mode,level;
//     fp32 temp_bullet_speed;
//     temp_chassis_behaviour_mode = chassis.chassis_behaviour_mode;
//     referee.get_shooter(temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat,temp_bullet_speed);
//     referee.get_id_board(temp_color,temp_robot_id,temp_game_progress,level);
//     can_receive.send_shooter_info(temp_shooter_barrel_heat_limit,temp_shooter_17mm_1_barrel_heat,temp_bullet_speed);
//     can_receive.send_id_borad_info(temp_color,temp_robot_id,temp_game_progress,temp_chassis_behaviour_mode,level);

//     super_cap.ready(can_receive.super_cap_is_ready);
// 		if(super_cap.super_cap_is_ready==0xFF&&referee.game_state.game_progress!=0x00)
// 		{
// 					super_cap.Expected_Power=referee.robot_state.chassis_power_limit-5;
// 					super_cap.run();
// 					super_cap.super_cap_trigger=1;
// 		}
// 	super_cap.feedback(can_receive.super_cap_receive);
// 	//ui_update_g_Ungroup();																																																																				



//     //cap.cap_read_data(can_receive.cap_receive.input_vot, can_receive.cap_receive.cap_vot, can_receive.cap_receive.input_current,can_receive.cap_receive.target_power);
// //TODO _data这里最好使用指针赋值,减少计算量,后续需修改
// #if CHASSIS_REMOTE_OPEN
//     remote_control.rc_ctrl.rc.ch[0] = can_receive.chassis_receive.ch_0;
//     remote_control.rc_ctrl.rc.ch[2] = can_receive.chassis_receive.ch_2;
//     remote_control.rc_ctrl.rc.ch[3] = can_receive.chassis_receive.ch_3;
//     remote_control.rc_ctrl.key.v = can_receive.chassis_receive.v;
//     remote_control.rc_ctrl.rc.s[1] = can_receive.chassis_receive.s1;
// #else
//     ;
// #endif
// }

// #ifdef __cplusplus //告诉编译器，这部分代码按C语言的格式进行编译，而不是C++的
// extern "C"
// {

//     // TODO 设备检测未更新
//     void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
//     {
//         CAN_RxHeaderTypeDef rx_header;
//         uint8_t rx_data[8];
//         if (hcan == &CHASSIS_CAN) //接底盘CAN 信息
//         {

//             HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
//             switch (rx_header.StdId)
//             {
//             //底盘动力电机
//             case CAN_MOTIVE_FR_MOTOR_ID:
//                 can_receive.get_motive_motor_measure(MOTIVE_FR_MOTOR, rx_data);
//                 // detect_hook(CHASSIS_MOTIVE_FR_MOTOR_TOE);
//                 break;
//             case CAN_MOTIVE_FL_MOTOR_ID:
//                 can_receive.get_motive_motor_measure(MOTIVE_FL_MOTOR, rx_data);
//                 // detect_hook(CHASSIS_MOTIVE_FL_MOTOR_TOE);
//                 break;
//             case CAN_MOTIVE_BL_MOTOR_ID:
//                 can_receive.get_motive_motor_measure(MOTIVE_BL_MOTOR, rx_data);
//                 // detect_hook(CHASSIS_MOTIVE_BL_MOTOR_TOE);
//                 break;
//             case CAN_MOTIVE_BR_MOTOR_ID:
//                 can_receive.get_motive_motor_measure(MOTIVE_BR_MOTOR, rx_data);
//                 // detect_hook(CHASSIS_MOTIVE_BR_MOTOR_TOE);
//                 break;
//                 // detect_hook(CHASSIS_MOTIVE_BR_MOTOR_TOE);
//                 break;

//             default:
//             {
//                 break;
//             }
//             }
//         }
//         else if (hcan == &BOARD_COM_CAN) //接底盘CAN 信息
//         {
//             a++;
//             HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
//             switch (rx_header.StdId)
//             {

//             case CAN_RC_BOARM_COM_ID:
//                 can_receive.receive_rc_board_com(rx_data);
//                 // detect_hook(BOARD_COM);
//                 break;

//             case CAN_GIMBAL_BOARD_COM_ID:
//                 can_receive.receive_gimbal_board_com(rx_data);
//                 // detect_hook(BOARD_COM);
//                 break;
//             case CAN_UI_COM_ID:
//                 can_receive.receive_ui_board_com(rx_data);
//                 break;
//             case CAN_WATT_ID:
//                 can_receive.get_watt_measure(rx_data);
//                 // detect_hook(CHASSIS_MOTIVE_BR_MOTOR_TOE);
//                 break;
// 			case CAN_SUPER_CAP_feedback_ID:
//                 can_receive.get_super_cap_power_data(rx_data);
//                 break;
//             case CAN_SUPER_CAP_ready_ID:
//                 can_receive.get_super_cap_ready_data(rx_data);
//                 break;
// 			case CAN_SUPER_CAP_safety_ID:
//                 can_receive.get_super_cap_safety_data(rx_data);
//                 break;
//             default:
//             {
//                 break;
//             }
//             }
//         }
//     }
//     // TODO 设备检查未更新
//     //遥控器串口
//     void USART3_IRQHandler(void)
//     {
//         if (huart3.Instance->SR & UART_FLAG_RXNE) //接收到数据
//         {
//             __HAL_UART_CLEAR_PEFLAG(&huart3);
//         }
//         else if (USART3->SR & UART_FLAG_IDLE)
//         {
//             static uint16_t this_time_rx_len = 0;

//             __HAL_UART_CLEAR_PEFLAG(&huart3);

//             if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
//             {
//                 /* Current memory buffer used is Memory 0 */

//                 // disable DMA
//                 //失效DMA
//                 __HAL_DMA_DISABLE(&hdma_usart3_rx);

//                 // get receive data length, length = set_data_length - remain_length
//                 //获取接收数据长度,长度 = 设定长度 - 剩余长度
//                 this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

//                 // reset set_data_lenght
//                 //重新设定数据长度
//                 hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

//                 // set memory buffer 1
//                 //设定缓冲区1
//                 hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;

//                 // enable DMA
//                 //使能DMA
//                 __HAL_DMA_ENABLE(&hdma_usart3_rx);

//                 if (this_time_rx_len == RC_FRAME_LENGTH)
//                 {
//                     remote_control.unpack(0);
//                     //记录数据接收时间
//                     detect_hook(DBUS_TOE);
//                     remote_control.sbus_to_usart1(0);
//                 }
//             }
//             else
//             {
//                 /* Current memory buffer used is Memory 1 */
//                 // disable DMA
//                 //失效DMA
//                 __HAL_DMA_DISABLE(&hdma_usart3_rx);

//                 // get receive data length, length = set_data_length - remain_length
//                 //获取接收数据长度,长度 = 设定长度 - 剩余长度
//                 this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

//                 // reset set_data_lenght
//                 //重新设定数据长度
//                 hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

//                 // set memory buffer 0
//                 //设定缓冲区0
//                 DMA1_Stream1->CR &= ~(DMA_SxCR_CT);

//                 // enable DMA
//                 //使能DMA
//                 __HAL_DMA_ENABLE(&hdma_usart3_rx);

//                 if (this_time_rx_len == RC_FRAME_LENGTH)
//                 {
//                     //处理遥控器数据
//                     remote_control.unpack(1);
//                     //记录数据接收时间
//                     detect_hook(DBUS_TOE);
//                     remote_control.sbus_to_usart1(1);
//                 }
//             }
//         }
//     }

//     // TODO 设备检查未更新
//     //裁判串口数据
//     void USART6_IRQHandler(void)
//     {
// 				buzzer_on(5,1000);
//         static volatile uint8_t res;
//         if (USART6->SR & UART_FLAG_IDLE)
//         {
//             __HAL_UART_CLEAR_PEFLAG(&huart6);

//             static uint16_t this_time_rx_len = 0;

//             if ((huart6.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
//             {
//                 __HAL_DMA_DISABLE(huart6.hdmarx);
//                 this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
//                 __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
//                 huart6.hdmarx->Instance->CR |= DMA_SxCR_CT;
//                 __HAL_DMA_ENABLE(huart6.hdmarx);
//                 fifo_s_puts(&referee.referee_fifo, (char *)(referee.usart6_buf[0]), this_time_rx_len);
//                 detect_hook(REFEREE_TOE);
//             }
//             else
//             {
//                 __HAL_DMA_DISABLE(huart6.hdmarx);
//                 this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
//                 __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
//                 huart6.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
//                 __HAL_DMA_ENABLE(huart6.hdmarx);
//                 fifo_s_puts(&referee.referee_fifo, (char *)(referee.usart6_buf[1]), this_time_rx_len);
//                 detect_hook(REFEREE_TOE);
//             }
//         }
//     }
// }
// #endif