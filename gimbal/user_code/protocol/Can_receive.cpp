#include "can_receive.h"


// #include "fifo.h"
// #include "struct_typedef.h"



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

/**
 * @brief          DM电机电流接收(云台上为yaw轴和pitch轴电机)
 * @param[out]     dm_motor: 指向电机数据的指针
 */
void Can_receive::get_dm_motor_measure(dm_motor_measure_t *dm_motor, uint8_t data[8])
{
    dm_motor->id = (data[0])&0x0F;
	dm_motor->state = (data[0])>>4;
	dm_motor->p_int=(data[1]<<8)|data[2];
	dm_motor->v_int=(data[3]<<4)|(data[4]>>4);
	dm_motor->t_int=((data[4]&0xF)<<8)|data[5];
	dm_motor->Tmos = (float)(data[6]);
	dm_motor->Tcoil = (float)(data[7]);
}
/**
 * @brief          DJI电机电流接收(云台上为摩擦轮电机和拨弹轮电机)
 * @param[out]     dji_motor: 指向电机数据的指针
 */
void Can_receive::get_dji_motor_measure(dji_motor_measure_t *dji_motor, uint8_t data[8])
{

    dji_motor->last_ecd = dji_motor->ecd;
    dji_motor->ecd = (uint16_t)(data[0] << 8 | data[1]);
    dji_motor->speed_rpm = (uint16_t)(data[2] << 8 | data[3]);
    dji_motor->given_current = (uint16_t)(data[4] << 8 | data[5]);
    dji_motor->temperate = data[6];

}



/**
 * @brief          发送发射电机控制电流(0x201,0x202,0x203)
 * @param[in]      left_fric: (0x201) 3508电机控制电流, 范围 [-16384,16384]
 * @param[in]      right_fric: (0x202) 3508电机控制电流, 范围 [-16384,16384]
 * @param[in]      trigger: (0x203) 3508电机控制电流, 范围 [-16384,16384]
 * @retval         none
 */
void Can_receive::can_cmd_shoot_motor(int16_t left_fric,int16_t right_fric,int16_t trigger,uint16_t ID)
{
    can_send_data[0] = left_fric >> 8;
    can_send_data[1] = left_fric;
    can_send_data[2] = right_fric >> 8;
    can_send_data[3] = right_fric;
    can_send_data[4] = trigger >> 8;
    can_send_data[5] = trigger;

    fdcanx_send_data(&SHOOT_CAN, ID , can_send_data, sizeof(can_cend_data));
}
/**
 * @brief          发送yaw和Pitch电机电流
 * @param[in]      yaw yaw轴电流
 * @param[in]      pitch pitch轴电流
 */
void Can_receive::can_cmd_dm_motor(int16_t yaw,int16_t pitch,uint16_t ID)
{
    can_send_data[0] = yaw >> 8;
    can_send_data[1] = yaw;
    can_send_data[2] = pitch >> 8;
    can_send_data[3] = pitch;
    can_send_data[4] = 0;
    can_send_data[5] = 0;
    can_send_data[6] = 0;
    can_send_data[7] = 0;
    fdcanx_send_data(&GIMBAL_CAN, ID , can_send_data, sizeof(can_send_data));
}


/**
 * @brief          返回云台控制电机 DM电机数据指针
 * @param[in]      i: 电机编号,范围[0,1]
 * @retval         电机数据指针
 */
const dm_motor_measure_t *Can_receive::get_dm_motor_measure_point(uint8_t i)
{
    return &gimbal_dm_motor[i];
}

/**
 * @brief          返回云台发射电机 DJI电机数据指针
 * @param[in]      i: 电机编号,范围[0,2]
 * @retval         电机数据指针
 */
const dji_motor_measure_t *Can_receive::get_dji_motor_measure_point(uint8_t i)
{
    return &shoot_motor[i];
}

//---------------------------达妙电机控制相关函数----------------------//
void Can_receive::mit_ctrl(fp32 pos,fp32 kp, fp32 kd, fp32 vel, fp32 tor, uint16_t id,uint16_t mode,esc_inf_t tmp)//mit模式下的控制
{
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    uint16_t ID = id + mode;

    pos_tmp = float_to_uint(pos,-tmp.pmax,tmp.pmax,16);
	vel_tmp = float_to_uint(vel,-tmp.vmax,tmp.vmax,12);
	tor_tmp = float_to_uint(tor,-tmp.tmax,tmp.tmax,12);
	kp_tmp  = float_to_uint(kp,  0, 500, 12);
	kd_tmp  = float_to_uint(kd,  0, 5, 12);

    can_send_data[0] = (pos_tmp >> 8);
	can_send_data[1] = pos_tmp;
	can_send_data[2] = (vel_tmp >> 4);
	can_send_data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	can_send_data[4] = kp_tmp;
	can_send_data[5] = (kd_tmp >> 4);
	can_send_data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	can_send_data[7] = tor_tmp;

    fdcanx_send_data(&GIMBAL_CAN, ID , can_send_data, sizeof(can_send_data));
}

int Can_receive::float_to_uint(fp32 x_float, fp32 x_min, fp32 x_max, int bits)
{
	fp32 span = x_max - x_min;
	fp32 offset = x_min;
	return (int) ((x_float-offset)*((fp32)((1<<bits)-1))/span);
}

fp32 Can_receive::uint_to_float(int x_int, fp32 x_min, fp32 x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	fp32 span = x_max - x_min;
	fp32 offset = x_min;
	return ((fp32)x_int)*span/((fp32)((1<<bits)-1)) + offset;
}

void Can_receive::ENABLE_DM_Motor_mode(uint16_t id,uint16_t mode)
{
    uint16_t ID =id+mode;
    
	can_send_data[0] = 0xFF;
	can_send_data[1] = 0xFF;
	can_send_data[2] = 0xFF;
	can_send_data[3] = 0xFF;
	can_send_data[4] = 0xFF;
	can_send_data[5] = 0xFF;
	can_send_data[6] = 0xFF;
	can_send_data[7] = 0xFC;

    fdcanx_send_data(&GIMBAL_CAN, ID , can_send_data, sizeof(can_send_data));
}

void Can_receive::DISABLE_DM_Motor_mode(uint16_t id,uint16_t mode)
{
    uint16_t ID =id+mode;
    
	can_send_data[0] = 0xFF;
	can_send_data[1] = 0xFF;
	can_send_data[2] = 0xFF;
	can_send_data[3] = 0xFF;
	can_send_data[4] = 0xFF;
	can_send_data[5] = 0xFF;
	can_send_data[6] = 0xFF;
	can_send_data[7] = 0xFD;

    fdcanx_send_data(&GIMBAL_CAN, ID , can_send_data, sizeof(can_send_data));
}

