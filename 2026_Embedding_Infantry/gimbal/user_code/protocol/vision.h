#ifndef __VISION_H
#define __VISION_H

#include "main.h"
#include "struct_typedef.h"



#define VISION_BUFFER_LEN 18


#define VISION_DATA_ERROR 0	  //视觉数据错误
#define VISION_DATA_CORRECT 1 //视觉数据错误

#define VISION_LEN_HEADER 3		  //帧头长
#define VISION_LEN_DATA 15		  //数据段长度,可自定义
#define VISION_SEND_LEN_PACKED 19 //发送数据包长度
#define VISION_READ_LEN_PACKED 12 //接受数据包长度


//起始字节,协议固定为0xA5
#define VISION_BEGIN (0xA5) //可更改
#define VISION_END (0xFF)	//帧尾


typedef __packed struct // 18 Byte
{
	/* 头 */
	uint8_t BEGIN; //帧头起始位,暂定0xA5
	uint8_t CmdID; //指令

	/* 数据 */
	float pitch_angle;
	float yaw_angle;


	uint8_t identify_target; //视野内是否有目标/是否识别到了目标   0否  1是


	uint8_t END;

} VisionRecvData_t;


typedef __packed struct
{
	uint8_t BEGIN; //帧头起始位,暂定0xA5
	uint8_t CmdID; //指令

	fp32 speed; //射速
	//uint8_t speed;

	fp32 yaw;

	fp32 pitch;

	//uint8_t color; //颜色

	fp32 roll;

	uint8_t END;

} VisionSendData_t;
extern uint8_t CmdID;
extern UART_HandleTypeDef huart1;

extern uint8_t Vision_Buffer[VISION_BUFFER_LEN]; //视觉数据暂存

//命令码ID,用来判断接收的是什么数据
void vision_read_data(uint8_t *ReadFormUart1,uint16_t Length);


void vision_send_data(uint8_t CmdID);

void vision_error_angle(float *yaw_angle_error, float *pitch_angle_error,float nowpitch);

void vision_angle(float *yaw_angle, float *pitch_angle);

extern void vision_init();

bool_t vision_if_find_target();





#endif
