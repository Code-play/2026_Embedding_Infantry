#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "main.h"
#include "bsp_fdcan.h"
#include "struct_typedef.h"
#include "ws2812.h"


#define CHASSIS_CAN hfdcan1




typedef enum
{
  //底盘动力电机接收ID  CAN1
  CAN_MOTIVE_FR_MOTOR_ID = 0x201,
  CAN_MOTIVE_FL_MOTOR_ID = 0x202,
  CAN_MOTIVE_BL_MOTOR_ID = 0x203,
  CAN_MOTIVE_BR_MOTOR_ID = 0x204,
  CAN_CHASSIS_MOTIVE_ALL_ID = 0x200,

} can_msg_id_e;


typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
} dji_motor_measure_t;








class Can_receive{
public:

//底盘电机
dji_motor_measure_t chassis_motive_motor[4];

//发送数组
uint8_t can_send_data[8];






void init();
void get_dji_motor_measure(dji_motor_measure_t *dji_motor, uint8_t data[8]);
void can_cmd_dji_motor(int16_t current1, int16_t current2, int16_t current3, int16_t current4,uint16_t ID);
const dji_motor_measure_t *get_motor_chassis_measure_point(uint8_t i);


};

#endif
