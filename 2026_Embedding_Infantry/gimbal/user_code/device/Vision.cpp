#include "Vision.h"

extern IMU imu;
void Vision::init(UART_HandleTypeDef *huart, uint8_t *Rx_buf, uint16_t Rx_buf_size)
{
    this->Rx_Buffer_Size = Rx_buf_size;
    UART_Init(huart, this->Rx_Buffer, this->Rx_Buffer_Size);
}

uint8_t vision_send_pack[50] = {0};

void Vision::send()
{
    int i; //循环发送次数
    uint16_t shoot_speed_limit;
    uint16_t bullet_speed;
    //get_shooter_shoot_speed_limit_and_bullet_speed(&shoot_speed_limit, &bullet_speed);
  
    this->vision_send_data.BEGIN = VISION_BEGIN;
  
    this->vision_send_data.CmdID = 0x01; //颜色
    this->vision_send_data.speed = 0;
    //
    this->vision_send_data.yaw = ANGLE_TO_RAD*imu.g_output_info.yaw;
    this->vision_send_data.pitch = ANGLE_TO_RAD*imu.g_output_info.pitch;
    this->vision_send_data.roll = ANGLE_TO_RAD*imu.g_output_info.roll;
    this->vision_send_data.END = 0xFF;
  
    memcpy(vision_send_pack, &vision_send_data, VISION_SEND_LEN_PACKED);

  //通过DMA发送数据，避免阻塞CPU
   //HAL_UART_Transmit_DMA(VISION_UART, vision_send_pack, VISION_SEND_LEN_PACKED);
  
    //将打包好的数据通过串口移位发送到上位机
				for (i = 0; i < VISION_SEND_LEN_PACKED; i++)
      {
           HAL_UART_Transmit(VISION_UART, &vision_send_pack[i], sizeof(vision_send_pack[0]), 0xFFF);
       }
    
  
    memset(vision_send_pack, 0, 50);
    }
void Vision::unpack()
{ 
//判断帧头数据是否为0xA5
if (Rx_Buffer[0] == VISION_BEGIN)
{
  //判断帧尾数据是否为0xff
  if (Rx_Buffer[17] == VISION_END)
  {

    //接收数据拷贝
    memcpy(&(this->vision_recv_data), Rx_Buffer, VISION_READ_LEN_PACKED);


    // //帧计算
    // Vision_Time_Test[NOW] = xTaskGetTickCount();
    // Vision_Ping = Vision_Time_Test[NOW] - Vision_Time_Test[LAST];//计算时间间隔
    // Vision_Time_Test[LAST] = Vision_Time_Test[NOW];
  }
}
}

void Vision::vision_get_angle(fp32 *yaw, fp32 *pitch)
{
    //计算绝对角度
    *yaw = this->vision_recv_data.yaw_angle;
    *pitch = this->vision_recv_data.pitch_angle;
}

bool_t Vision::vision_if_find_target()
{
	return vision_recv_data.identify_target;
}