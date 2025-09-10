#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "main.h"
#include "bsp_fdcan.h"
#include "struct_typedef.h"
#include "ws2812.h"


#define GIMBAL_PITCH_CAN hfdcanx
#define GIMBAL_YAW_CAN  hfdcanx


typedef enum
{
  //底盘动力电机接收ID  CAN1
  CAN_MOTIVE_FR_MOTOR_ID = 0x201,
  CAN_MOTIVE_FL_MOTOR_ID = 0x202,
  CAN_MOTIVE_BL_MOTOR_ID = 0x203,
  CAN_MOTIVE_BR_MOTOR_ID = 0x204,
  CAN_CHASSIS_MOTIVE_ALL_ID = 0x200,

} can_msg_id_e;

//DJI 电机数据结构体
typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
} dji_motor_measure_t;

//DM 电机数据结构体
typedef struct 
{
  int id;
  int state;
  int p_int;
  int v_int;
  int t_int;
  fp32 Tmos;
  fp32 Tcoil;
}dm_mototr_measure_t;



//底盘接收数据结构体
typedef struct
{
  //遥控器数据
  int16_t ch_0;
  int16_t ch_2;
  int16_t ch_3;
  uint16_t v;

  //云台状态
  uint8_t s1;
  uint8_t gimbal_behaviour;
  fp32 gimbal_yaw_angle;

} chassis_receive_t;

//底盘发送数据结构体
typedef struct
{
  //测试热量及ID
  uint16_t shooter_barrel_heat_limit;//17mm测速热量上限
  uint16_t shooter_17mm_1_barrel_heat; //1号17mm测速实时热量
  fp32 bullet_speed;        // 17mm测速实时射速

  uint8_t color;               //判断红蓝方
  uint8_t robot_id;            //机器人编号
  uint8_t chassis_behaviour;
  uint8_t game_progress;

} chassis_send_t;




class Can_receive{
public:

//底盘电机
//dji_motor_measure_t chassis_motive_motor[4];

//发送数组
uint8_t can_send_data[8];


//板间通信
//底盘接收信息
chassis_receive_t chassis_receive;
//底盘发送信息
chassis_send_t chassis_send;



void init();
void get_dji_motor_measure(dji_motor_measure_t *dji_motor, uint8_t data[8]);
void can_cmd_dji_motor(int16_t current1, int16_t current2, int16_t current3, int16_t current4,uint16_t ID);
const dji_motor_measure_t *get_motor_chassis_measure_point(uint8_t i);


};

#endif
