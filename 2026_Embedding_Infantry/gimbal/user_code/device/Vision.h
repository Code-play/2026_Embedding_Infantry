#ifndef VISION_H
#define VISION_H

#include "main.h"
#include "bsp_uart.h"
#include "ws2812.h"
#include "imu.h"
#include "Referee.h"
//#include "gimbal.h"

#define UART_VISION USART1
#define VISION_UART (&huart1)
#define VISION_RX_BUFFER_SIZE 18

#define VISION_BEGIN (0xA5) //可更改
#define VISION_END (0xFF)	//帧尾

#define VISION_SEND_LEN_PACKED 19 //发送数据包长度
#define VISION_READ_LEN_PACKED 18 //接受数据包长度

typedef enum
{
	VISION_MANU = 0,
	VISION_BUFF = 1,
	VISION_AUTO = 2,
} VisionActData_t; //视觉模式选择

// STM32接收,直接将串口接收到的数据拷贝进结构体 18帧
typedef __packed struct // 18 Byte
{
	/* 头 */
	uint8_t BEGIN; //帧头起始位,暂定0xA5
	uint8_t CmdID; //指令

	/* 数据 */
	float pitch_angle;
	float yaw_angle;
	float distance;			 //距离
	uint8_t centre_lock;	 //是否瞄准到了中间  0没有  1瞄准到了
	uint8_t identify_target; //视野内是否有目标/是否识别到了目标   0否  1是
	uint8_t identify_buff;	 //打符时是否识别到了目标，1是，2识别到切换了装甲，0没识别到

	uint8_t END;

} VisionRecvData_t;

// STM32发送,直接将打包好的数据一个字节一个字节地发送出去
typedef __packed struct
{
	uint8_t BEGIN; //帧头起始位,暂定0xA5
	uint8_t CmdID; //颜色

	fp32 speed; //射速

	fp32 yaw;

	fp32 pitch;

	fp32 roll;

	uint8_t END;

} VisionSendData_t;

class Vision
{
public:
    VisionRecvData_t vision_recv_data;
    VisionSendData_t vision_send_data;

    //数据接收
    uint8_t Rx_Buffer[ VISION_READ_LEN_PACKED];
    uint16_t Rx_Buffer_Size;
    
    void init(UART_HandleTypeDef *huart,uint8_t *Rx_buf,uint16_t Rx_buf_size);
    void send();
    void unpack();
	void vision_get_angle(fp32 *yaw, fp32 *pitch);
   
	bool_t vision_if_find_target();

};

extern Referee referee;

#endif
