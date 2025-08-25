// #ifndef REFEREE_H
// #define REFEREE_H

// #include "main.h"

// #include "struct_typedef.h"

// #ifdef __cplusplus
// extern "C"
// {
// #endif

// #include "fifo.h"
// #include "bsp_buzzer.h"
// #ifdef __cplusplus
// }
// #endif

// #define USART_RX_BUF_LENGHT 512
// #define REFEREE_FIFO_BUF_LENGTH 1024

// #define HEADER_SOF 0xA5
// #define REF_PROTOCOL_FRAME_MAX_SIZE 128

// #define REF_PROTOCOL_HEADER_SIZE sizeof(frame_header_struct_t)
// #define REF_PROTOCOL_CMD_SIZE 2
// #define REF_PROTOCOL_CRC16_SIZE 2
// #define REF_HEADER_CRC_LEN (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE)
// #define REF_HEADER_CRC_CMDID_LEN (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE + sizeof(uint16_t))
// #define REF_HEADER_CMDID_LEN (REF_PROTOCOL_HEADER_SIZE + sizeof(uint16_t))

// #pragma pack(push, 1)

// typedef enum
// {
//     GAME_STATE_CMD_ID = 0x0001,                 //比赛状态
//     GAME_RESULT_CMD_ID = 0x0002,                //比赛结果
//     GAME_ROBOT_HP_CMD_ID = 0x0003,              //机器人血量
//     FIELD_EVENTS_CMD_ID = 0x0101,               //场地事件
//     REFEREE_WARNING_CMD_ID = 0x0104,            //裁判警告数据
//     ROBOT_STATE_CMD_ID = 0x0201,                //机器人性能体系数据
//     POWER_HEAT_DATA_CMD_ID = 0x0202,            //底盘缓冲能量和射击热量
//     ROBOT_POS_CMD_ID = 0x0203,                  //机器人位置数据
//     BUFF_MUSK_CMD_ID = 0x0204,                  //机器人增益和底盘能量数据
//     ROBOT_HURT_CMD_ID = 0x0206,                 //伤害状态数据
//     SHOOT_DATA_CMD_ID = 0x0207,                 //射击数据
//     BULLET_REMAINING_CMD_ID = 0x0208,           //允许发弹量
//     RFID_STATUS_CMD_ID = 0x0209,                //RFID状态
//     GROUND_ROBOT_POSITION_CMD_ID=0x020B,        //地面机器人位置数据
//     SENTRY_INFO_CMD_ID=0x020D,                  //哨兵信息数据
//     STUDENT_INTERACTIVE_DATA_CMD_ID = 0x0301,   //机器人交互数据
//     IDCustomData,
// } referee_cmd_id_t;
// typedef struct
// {
//     uint8_t SOF;
//     uint16_t data_length;
//     uint8_t seq;
//     uint8_t CRC8;
// } frame_header_struct_t;

// typedef enum
// {
//     STEP_HEADER_SOF = 0,
//     STEP_LENGTH_LOW = 1,
//     STEP_LENGTH_HIGH = 2,
//     STEP_FRAME_SEQ = 3,
//     STEP_HEADER_CRC8 = 4,
//     STEP_DATA_CRC16 = 5,
// } unpack_step_e;

// typedef struct
// {
//     frame_header_struct_t *p_header;
//     uint16_t data_len;
//     uint8_t protocol_packet[REF_PROTOCOL_FRAME_MAX_SIZE];
//     unpack_step_e unpack_step;
//     uint16_t index;
// } unpack_data_t;

// #pragma pack(pop)

// //***********************数据包结构体*******************//

// #define RED 0
// #define BLUE 1

// typedef enum
// {
//     RED_HERO = 1,
//     RED_ENGINEER = 2,
//     RED_STANDARD_1 = 3,
//     RED_STANDARD_2 = 4,
//     RED_STANDARD_3 = 5,
//     RED_AERIAL = 6,
//     RED_SENTRY = 7,
//     RED_RADAR = 9,
//     BLUE_HERO = 101,
//     BLUE_ENGINEER = 102,
//     BLUE_STANDARD_1 = 103,
//     BLUE_STANDARD_2 = 104,
//     BLUE_STANDARD_3 = 105,
//     BLUE_AERIAL = 106,
//     BLUE_SENTRY = 107,
//     BLUE_RADAR = 109,
// } robot_id_t;
// typedef enum
// {
//     PROGRESS_UNSTART = 0,
//     PROGRESS_PREPARE = 1,
//     PROGRESS_SELFCHECK = 2,
//     PROGRESS_5sCOUNTDOWN = 3,
//     PROGRESS_BATTLE = 4,
//     PROGRESS_CALCULATING = 5,
// } game_progress_t;

// typedef __packed struct // 0001
// {
//     uint8_t game_type : 4;
//     uint8_t game_progress : 4;
//     uint16_t stage_remain_time;
//     uint64_t SyncTimeStamp;
// } ext_game_state_t;

// typedef __packed struct // 0002
// {
//     uint8_t winner;
// } ext_game_result_t;

// typedef __packed struct
// {

//     uint16_t red_1_robot_HP;
//     uint16_t red_2_robot_HP;
//     uint16_t red_3_robot_HP;
//     uint16_t red_4_robot_HP;
//     uint16_t red_5_robot_HP;
//     uint16_t red_7_robot_HP;
//     uint16_t red_outpost_HP;
//     uint16_t red_base_HP;


//     uint16_t blue_1_robot_HP;
//     uint16_t blue_2_robot_HP;
//     uint16_t blue_3_robot_HP;
//     uint16_t blue_4_robot_HP;
//     uint16_t blue_5_robot_HP;
//     uint16_t blue_7_robot_HP;
//     uint16_t blue_outpost_HP;
//     uint16_t blue_base_HP;
// } ext_game_robot_HP_t;
// typedef __packed struct // 0101
// {
//     uint32_t event_type;
// } ext_event_data_t;



// typedef __packed struct
// {
//     uint8_t level;
//     uint8_t offending_robot_id;
//     uint8_t count;
// } ext_referee_warning_t;//mychange


// typedef __packed struct // 0x0105
// {
//     uint8_t dart_remaining_time;
//     uint16_t dart_info;
// } ext_dart_remaining_time_t;

// typedef __packed struct // 0x0201
// {
//     uint8_t robot_id; 
//     uint8_t robot_level; 
//     uint16_t current_HP; 
//     uint16_t maximum_HP; 
//     uint16_t shooter_barrel_cooling_value; 
//     uint16_t shooter_barrel_heat_limit; 
//     uint16_t chassis_power_limit; 
//     uint8_t power_management_gimbal_output : 1; 
//     uint8_t power_management_chassis_output : 1; 
//     uint8_t power_management_shooter_output : 1;

// } ext_game_robot_state_t;

// typedef __packed struct // 0x0202
// {
//     uint16_t chassis_voltage; //无
//     uint16_t chassis_current; //无
//     float chassis_power;      //无
//     uint16_t buffer_energy;     
//     uint16_t shooter_17mm_1_barrel_heat; 
//     uint16_t shooter_17mm_2_barrel_heat; 
//     uint16_t shooter_42mm_barrel_heat;
// } ext_power_heat_data_t;

// typedef __packed struct // 0x0203
// {
//     float x; 
//     float y; 
//     float yaw;
// } ext_game_robot_pos_t;

// typedef __packed struct // 0x0204
// {
//     uint8_t recovery_buff; 
//     uint8_t cooling_buff; 
//     uint8_t defence_buff; 
//     uint8_t vulnerability_buff; 
//     uint16_t attack_buff;
//     uint8_t remaining_energy;
// } ext_buff_musk_t;

// typedef __packed struct // 0x0205
// {
//     uint8_t airforce_status; 
//     uint8_t time_remain;
// } aerial_robot_energy_t;

// typedef __packed struct // 0x0206
// {
//     uint8_t armor_id : 4; 
//     uint8_t HP_deduction_reason : 4;
// } ext_robot_hurt_t;

// typedef __packed struct // 0x0207
// {
//     uint8_t bullet_type; 
//     uint8_t shooter_number; 
//     uint8_t launching_frequency; 
//     float initial_speed;
// } ext_shoot_data_t;

// typedef __packed struct //0x208
// {
//     uint16_t projectile_allowance_17mm; 
//     uint16_t projectile_allowance_42mm; 
//     uint16_t remaining_gold_coin;
// } ext_bullet_remaining_t;

// typedef __packed struct //0x209
// {
//     uint32_t rfid_status;
// } ext_rfid_status_t;

// typedef __packed struct // 0x020A
// {
//     uint8_t dart_launch_opening_status; 
//     uint8_t reserved; 
//     uint16_t target_change_time; 
//     uint16_t latest_launch_cmd_time;
// } ext_dart_client_cmd_t;

// typedef __packed struct //0x20B
// { 
//  float hero_x; 
//  float hero_y; 
//  float engineer_x; 
//  float engineer_y; 
//  float standard_3_x; 
//  float standard_3_y; 
//  float standard_4_x; 
//  float standard_4_y; 
//  float standard_5_x; 
//  float standard_5_y; 
// }ground_robot_position_t;


// typedef __packed struct //0x20C
// { 
//     uint8_t mark_progress;
// }radar_mark_data_t;

// typedef __packed struct  //0x20D
// { 
//  uint32_t sentry_info; 
//  uint16_t sentry_info_2; 
// } sentry_info_t;

// typedef __packed struct //0x20E
// { 
//  uint8_t radar_info; 
// } radar_info_t;

// typedef __packed struct //0x0301
// {
//     uint16_t data_cmd_id; 
//     uint16_t sender_id; 
//     uint16_t receiver_id; 
//     uint8_t user_data[112];
// }ext_student_interactive_data_t;


// typedef __packed struct
// {
//     fp32 data1;
//     fp32 data2;
//     fp32 data3;
//     uint8_t data4;
// } custom_data_t;

// typedef __packed struct
// {
//     uint8_t data[64];
// } ext_up_stream_data_t;

// typedef __packed struct
// {
//     uint8_t data[32];
// } ext_download_stream_data_t;

// extern UART_HandleTypeDef huart6;

// class Referee
// {

// public:
//     uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];
//     fifo_s_t referee_fifo;
//     uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];

//     //裁判结构体数据
//     frame_header_struct_t referee_receive_header;                //接受报文
//     frame_header_struct_t referee_send_header;                   //发送报文
//     ext_game_state_t game_state;                                 //比赛状态
//     ext_game_result_t game_result;                               //比赛结果
//     ext_game_robot_HP_t game_robot_HP;                         //场上机器人的血量
//     ext_event_data_t field_event;                                //场地事件数据
//     ext_referee_warning_t referee_warning;                     //裁判警告信息  己方警告发生后发送
//     ext_game_robot_state_t robot_state;                          //比赛机器人状态
//     ext_power_heat_data_t power_heat_data;                     //实时功率热量数据
//     ext_game_robot_pos_t game_robot_pos;                       //机器人位置
//     ext_buff_musk_t buff_musk;                                 //机器人增益
//     ext_robot_hurt_t robot_hurt;                               //伤害来源
//     ext_shoot_data_t shoot_data;                               //实时射击信息
//     ext_bullet_remaining_t bullet_remaining;                   //子弹剩余发射数
//     ext_rfid_status_t rfid_status;                             //RFID状态
//     ext_student_interactive_data_t student_interactive_data;

//     uint8_t Judge_Self_ID;        //当前机器人的ID
//     uint16_t Judge_SelfClient_ID; //发送者机器人对应的客户端ID

//     uint8_t Color;

//     void init();

//     void unpack(); //对数据进行解包

//     void init_referee_struct_data();

//     void referee_data_solve(uint8_t *frame);

//     //*************************数据查询接口*********************************//
//     void get_shooter(uint16_t &shooter_barrel_heat_limit, uint16_t &shooter_17mm_1_barrel_heat, fp32 &bullet_speed);
//     void get_id_board(uint8_t &color, uint8_t &robot_id, uint8_t &game_progress,uint8_t &level);
//     void get_color(uint8_t *color);
//     //是否被击打
//     bool_t if_hit();

//     void determine_ID(void);
// };

// #endif