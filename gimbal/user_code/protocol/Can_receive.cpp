#include "cmsis_os.h"
#include "main.h"
#include "can_receive.h"
#include "bsp_fdcan.h"
#include "fdcan.h"
// #include "fifo.h"
// #include "struct_typedef.h"

// extern CAN_HandleTypeDef hcan1;
// extern CAN_HandleTypeDef hcan2;

void Can_receive::init()
{
    can_bsp_init();
}


// void Can_receive::receive_rc_board_com(uint8_t data[8])
// {
//     chassis_receive.ch_0 = (int16_t)(data[0] << 8 | data[1]);
//     chassis_receive.ch_2 = (int16_t)(data[2] << 8 | data[3]);
//     chassis_receive.ch_3 = (int16_t)(data[4] << 8 | data[5]);
//     chassis_receive.v = (uint16_t)(data[6] << 8 | data[7]);
// }

// void Can_receive::receive_gimbal_board_com(uint8_t data[8])
// {
//     chassis_receive.s1 = data[0];
//     chassis_receive.gimbal_behaviour = data[1];
//     chassis_receive.gimbal_yaw_angle = (fp32)(int32_t)(data[2] << 24 | data[3] << 16 | data[4] << 8 | data[5]) / 1000;
// }
// void Can_receive::receive_ui_board_com(uint8_t data[8])
// {
//     chassis_receive.auto_state = data[0];
//     chassis_receive.aim_state = data[1];
//     chassis_receive.fric_state = data[2];
//     chassis_receive.gimbal_pitch_angle = (fp32)(int16_t)(data[3] << 8 | data[4]);;
//     chassis_receive.v = (uint16_t)(data[5] << 8 | data[6]);
// }

// void Can_receive::send_shooter_info(uint16_t shooter_barrel_heat_limit, uint16_t shooter_17mm_1_barrel_heat, fp32 bullet_speed)
// {
//     //数据填充
//     chassis_send.shooter_barrel_heat_limit = shooter_barrel_heat_limit;
//     chassis_send.shooter_17mm_1_barrel_heat = shooter_17mm_1_barrel_heat;
//     chassis_send.bullet_speed = bullet_speed;

//     uint32_t send_mail_box;
//     chassis_tx_message.StdId = CAN_SHOOTER_COM_ID;
//     chassis_tx_message.IDE = CAN_ID_STD;
//     chassis_tx_message.RTR = CAN_RTR_DATA;
//     chassis_tx_message.DLC = 0x08;
//     uint32_t temp_bullet_speed_int; 
//     memcpy(&temp_bullet_speed_int, &bullet_speed, sizeof(bullet_speed));
//     chassis_can_send_data[0] = shooter_barrel_heat_limit >> 8;
//     chassis_can_send_data[1] = shooter_barrel_heat_limit;
//     chassis_can_send_data[2] = shooter_17mm_1_barrel_heat >> 8;
//     chassis_can_send_data[3] = shooter_17mm_1_barrel_heat;
//     chassis_can_send_data[4] = temp_bullet_speed_int >> 24;
//     chassis_can_send_data[5] = temp_bullet_speed_int >> 16;
//     chassis_can_send_data[6] = temp_bullet_speed_int >> 8;
//     chassis_can_send_data[7] = temp_bullet_speed_int;

//     HAL_CAN_AddTxMessage(&BOARD_COM_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
// }

// void Can_receive::send_id_borad_info(uint8_t color, uint8_t robot_id, uint8_t game_progress, uint8_t chassis_behaviour_mode,uint8_t level)
// {
//     //数据填充
//     chassis_send.chassis_behaviour = chassis_behaviour_mode;
//     chassis_send.game_progress = game_progress;
//     chassis_send.color = color;
//     chassis_send.robot_id = robot_id;


//     uint32_t send_mail_box;
//     chassis_tx_message.StdId = CAN_ID_COM_ID;
//     chassis_tx_message.IDE = CAN_ID_STD;
//     chassis_tx_message.RTR = CAN_RTR_DATA;
//     chassis_tx_message.DLC = 0x08;
//     chassis_can_send_data[0] = game_progress;
//     chassis_can_send_data[1] = chassis_behaviour_mode;
//     chassis_can_send_data[2] = color;
//     chassis_can_send_data[3] = robot_id;
//     chassis_can_send_data[4] = level;
//     chassis_can_send_data[5] = 0;
//     chassis_can_send_data[6] = 0;
//     chassis_can_send_data[7] = 0;

//     HAL_CAN_AddTxMessage(&BOARD_COM_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
// }














void Can_receive::get_dji_motor_measure(dji_motor_measure_t *dji_motor, uint8_t data[8])
{

    dji_motor->last_ecd = dji_motor->ecd;
    dji_motor->ecd = (uint16_t)(data[0] << 8 | data[1]);
    dji_motor->speed_rpm = (uint16_t)(data[2] << 8 | data[3]);
    dji_motor->given_current = (uint16_t)(data[4] << 8 | data[5]);
    dji_motor->temperate = data[6];

}



/**
 * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
 * @param[in]      current1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
 * @param[in]      current2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
 * @param[in]      current3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
 * @param[in]      current4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
 * @retval         none
 */
void Can_receive::can_cmd_dji_motor(int16_t current1, int16_t current2, int16_t current3, int16_t current4,uint16_t ID)
{
    
    can_send_data[0] = current1 >> 8;
    can_send_data[1] = current1;
    can_send_data[2] = current2 >> 8;
    can_send_data[3] = current2;
    can_send_data[4] = current3 >> 8;
    can_send_data[5] = current3;
    can_send_data[6] = current4 >> 8;
    can_send_data[7] = current4;
    fdcanx_send_data(&CHASSIS_CAN, ID, can_send_data, sizeof(can_send_data));
}



const dji_motor_measure_t *Can_receive::get_motor_chassis_measure_point(uint8_t i)
{
    return &chassis_motive_motor[i];
}

