// #ifndef CAN_RECEIVE_H
// #define CAN_RECEIVE_H

// #include "main.h"

// #include "struct_typedef.h"

// extern CAN_HandleTypeDef hcan1;
// extern CAN_HandleTypeDef hcan2;

// #define CHASSIS_CAN hcan2
// #define BOARD_COM_CAN hcan1

// //底盘动力电机编号
// enum motive_chassis_motor_id_e
// {
//   //底盘动力电机接收
//   MOTIVE_FR_MOTOR = 0,
//   MOTIVE_FL_MOTOR,
//   MOTIVE_BL_MOTOR,
//   MOTIVE_BR_MOTOR,
// };

// /* CAN send and receive ID */
// typedef enum
// {
//   //底盘动力电机接收ID  CAN2
//   CAN_MOTIVE_FR_MOTOR_ID = 0x201,
//   CAN_MOTIVE_FL_MOTOR_ID = 0x202,
//   CAN_MOTIVE_BL_MOTOR_ID = 0x203,
//   CAN_MOTIVE_BR_MOTOR_ID = 0x204,
//   CAN_CHASSIS_MOTIVE_ALL_ID = 0x200,

//   //板间通信ID
//   CAN_RC_BOARM_COM_ID = 0x101,
//   CAN_GIMBAL_BOARD_COM_ID = 0x102,
//   CAN_ID_COM_ID = 0x303 ,
//   CAN_SHOOTER_COM_ID = 0x304,
//   CAN_UI_COM_ID = 0x305,

//   //功率
//   CAN_WATT_ID = 0x212,
//   CAN_SUPER_CAP_safety_ID=0x006,
//   CAN_SUPER_CAP_init_ID=0x002,
//   CAN_SUPER_CAP_feedback_ID=0x003,
//   CAN_SUPER_CAP_crtl_ID=0x004,
//   CAN_SUPER_CAP_ready_ID=0x005,



// } can_msg_id_e;

// // rm motor data
// typedef struct
// {
//   uint16_t ecd;
//   int16_t speed_rpm;
//   int16_t given_current;
//   uint8_t temperate;
//   int16_t last_ecd;
// } motor_measure_t;

// // TODO 超电还未对接
// //  //rm motor data
// //  typedef struct
// //  {
// //    fp32 input_vot;
// //    fp32 supercap_vot;
// //    fp32 input_current;
// //    fp32 target_power;
// //  } super_cap_measure_t;

// //底盘接收数据结构体
// typedef struct
// {
//   //遥控器数据
//   int16_t ch_0;
//   int16_t ch_2;
//   int16_t ch_3;
//   uint16_t v;

//   //云台状态
//   uint8_t s1;
//   uint8_t gimbal_behaviour;
//   fp32 gimbal_yaw_angle;

//   // UI状态
//   fp32 gimbal_pitch_angle;
//   bool_t auto_state;
//   bool_t aim_state;
//   bool_t fric_state;
// } chassis_receive_t;

// //底盘发送数据结构体
// typedef struct
// {
//   //测试热量及ID
//   uint16_t shooter_barrel_heat_limit;//17mm测速热量上限
//   uint16_t shooter_17mm_1_barrel_heat; //1号17mm测速实时热量
//   fp32 bullet_speed;        // 17mm测速实时射速

//   uint8_t color;               //判断红蓝方
//   uint8_t robot_id;            //机器人编号
//   uint8_t chassis_behaviour;
//   uint8_t game_progress;

// } chassis_send_t;

// typedef struct
// {
//   float input_vot;     //输入电压
//   float cap_vot;       //超级电容电压
//   float input_current; //输入电流
//   float target_power;  //目标功率
// } cap_receive_t;


// typedef struct {
//   fp32 chassis_voltage;
//   fp32 chassis_current;
//   float chassis_power;
// } chassis_watt_t;

// typedef struct {
//   fp32 vcap;
//   fp32 WorkIntensity1;
//   fp32 WorkIntensity2;
//   fp32 Pchassis;
// } super_cap_t;



// class Can_receive
// {
// public:
//   //动力电机反馈数据结构体
//   motor_measure_t chassis_motive_motor[4];
//   chassis_watt_t watt_data;
//   //发送数据结构体
//   CAN_TxHeaderTypeDef chassis_tx_message;
//   uint8_t chassis_can_send_data[8];
//   uint8_t super_cap_can_send_init_data;
//   uint8_t super_cap_can_send_safety_data[8];
//   uint8_t super_cap_can_send_ready_data;
//   uint8_t super_cap_can_send_crtl_data[3];
//   uint8_t super_cap_is_ready;
// 	uint8_t super_cap_safety[8];

//   //板间通信
//   //底盘接收信息
//   chassis_receive_t chassis_receive;

//   chassis_send_t chassis_send;

//   //超电数据
//   super_cap_t super_cap_receive;

//   void init();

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
//  //获取超级电容准备帧
//  void get_super_cap_ready_data(uint8_t data[8]);
//  // 获取超级电容的电压，工作模式，功率
//  void get_super_cap_power_data(uint8_t data[8]);
//  //发送初始化帧
//  void set_super_cap_init(uint8_t data);
//  //发送控制帧
//  void set_super_cap_crtl(uint8_t data[3]);
 
//  void get_super_cap_safety_data(uint8_t data[8]);
// };

// #endif
