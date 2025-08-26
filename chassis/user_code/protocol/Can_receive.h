#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "main.h"
#include "bsp_fdcan.h"
#include "struct_typedef.h"
#include "ws2812.h"


#define CHASSIS_CAN hfdcan1
#define BOARD_COM_CAN hfdcan2

// //底盘动力电机编号
// enum motive_chassis_motor_id_e
// {
//   //底盘动力电机接收
//   MOTIVE_FR_MOTOR = 0,
//   MOTIVE_FL_MOTOR,
//   MOTIVE_BL_MOTOR,
//   MOTIVE_BR_MOTOR,
// };

/* CAN send and receive ID */
typedef enum
{
  //底盘动力电机接收ID  CAN1
  CAN_MOTIVE_FR_MOTOR_ID = 0x201,
  CAN_MOTIVE_FL_MOTOR_ID = 0x202,
  CAN_MOTIVE_BL_MOTOR_ID = 0x203,
  CAN_MOTIVE_BR_MOTOR_ID = 0x204,
  CAN_CHASSIS_MOTIVE_ALL_ID = 0x200,
  
  //板间通信ID
  CAN_RC_BOARM_COM_ID = 0x101,
  CAN_GIMBAL_BOARD_COM_ID = 0x102,
  CAN_ID_COM_ID = 0x303 ,
  CAN_SHOOTER_COM_ID = 0x304,
  CAN_UI_COM_ID = 0x305,

  //功率
  CAN_WATT_ID = 0x212,
  CAN_SUPER_CAP_safety_ID=0x006,
  CAN_SUPER_CAP_init_ID=0x002,
  CAN_SUPER_CAP_feedback_ID=0x003,
  CAN_SUPER_CAP_crtl_ID=0x004,
  CAN_SUPER_CAP_ready_ID=0x005,



} can_msg_id_e;


typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
} dji_motor_measure_t;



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
dji_motor_measure_t chassis_motive_motor[4];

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

//   //电机数据接收
//   void get_motive_motor_measure(uint8_t num, uint8_t data[8]);
//   void get_watt_measure(uint8_t data[8]);
//   void can_cmd_chassis_motive_motor(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4); //动力电机数据

//   void can_cmd_chassis_motive_motor_reset_ID();

//   const motor_measure_t *get_chassis_motive_motor_measure_point(uint8_t i);
//   const chassis_watt_t *get_chaiisi_power_measure_point();
//   //板间通信函数
//   void receive_rc_board_com(uint8_t data[8]);

//   void receive_gimbal_board_com(uint8_t data[8]);

//   void receive_ui_board_com(uint8_t data[8]);

//   void send_shooter_info(uint16_t shooter_barrel_heat_limit, uint16_t shooter_17mm_1_barrel_heat, fp32 bullet_speed);
//   void send_id_borad_info(uint8_t color, uint8_t robot_id, uint8_t game_progress, uint8_t chassis_behaviour_mode,uint8_t level);

};

#endif
