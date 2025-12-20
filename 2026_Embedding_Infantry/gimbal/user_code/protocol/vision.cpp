// #include "vision.h"
// #include "struct_typedef.h"
// #include "string.h"
// #include "imu.h"
// #include "tim.h"
// #include "CRC8_CRC16.h"
// #include "gimbal.h"
// #include "VT13.h"
// //#include "bsp_usart.h"


// int g=3;

// uint8_t Vision_Buffer[VISION_BUFFER_LEN]; //视觉数据暂存

// extern RC_ctrl_t rc_ctrl;
// extern IMU imu_up;
// extern IMU imu_down;
// extern Gimbal gimbal;



// VisionRecvData_t VisionRecvData; //接收数据结构体

// VisionSendData_t VisionSendData; //发送数据结构体

// //是否识别到装甲板
// bool_t if_identify_target = FALSE;



// //滴答定时器计数变量 ,49天后溢出
// volatile uint32_t sysTickUptime=0;

// void vision_init()
// {
//   UART_Init(&huart1, Vision_Buffer, VISION_BUFFER_LEN);
//   VisionRecvData.pitch_angle = 0;
//   VisionRecvData.yaw_angle = 0;
//   VisionRecvData.identify_target = 0; //视野内是否有目标/是否识别到了目标   0否  1是

// }


// /**
//   * @brief          定时器周期给视觉发送陀螺仪数据
//   * @param[in]      htim:定时器指针
//   * @retval         none
//   * 迁移至主函数中
//   */
// // void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// // {
  
// //   if (htim == &htim1)
// //   {
// //     time++;
// //     if(send_cnt++ % 10 == 0)
// //     {
      
// //       vision_send_data(0x02);
// //     }
// //   }
// // }

// void vision_read_data(uint8_t *ReadFormUart,uint16_t Length)
// {
//  if (ReadFormUart[0] == VISION_BEGIN)
//  {
   
//    if (ReadFormUart[11] == VISION_END)
//    {
//      //接收数据拷贝
//      memcpy(&VisionRecvData, ReadFormUart, VISION_READ_LEN_PACKED);

//      if (VisionRecvData.identify_target == TRUE){
//         if_identify_target = TRUE; // 识别到装甲板

//      }
//      else{
//         if_identify_target = FALSE; // 未识别到装甲板

//      }

//    }
//  }
// }

// /**
//   * @brief  发送视觉指令
//   * @param  CmdID
//   * @retval void
//   * @attention  按协议打包好数据发送
//   *				CmdID   0x00   关闭视觉
//   *				CmdID   0x01   识别红色装甲
//   *				CmdID   0x02   识别蓝色装甲
//   *				CmdID   0x03   小符
//   *				CmdID   0x04   大符
//   */
// uint8_t vision_send_pack[19] = {0};
// uint8_t CmdID = 0;
// void vision_send_data(uint8_t CmdID)
// {
  

//   VisionSendData.BEGIN = VISION_BEGIN;
//   VisionSendData.CmdID = can_receive.referee_receive.color; //颜色
//   VisionSendData.yaw = gimbal.gimbal_yaw_motor.gyro_angle;
//   VisionSendData.pitch = gimbal.gimbal_pitch_motor.encode_angle;
//   VisionSendData.roll = 3;
//   VisionSendData.speed = can_receive.referee_receive.bullet_speed;
//   VisionSendData.END = 0xFF;

//   memcpy(vision_send_pack, &VisionSendData, VISION_SEND_LEN_PACKED);

//   UART_Send_Data(&huart1, vision_send_pack, VISION_SEND_LEN_PACKED); //发送数据包
  
// }


// void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
//     if (huart == &huart1) {
//         // DMA 发送完成后才清零
//         memset(vision_send_pack, 0, VISION_SEND_LEN_PACKED);
//     }
// }

// //调解自瞄的跟随速度
// uint16_t yaw_para = 50;
// uint16_t pitch_para =500;


// void vision_angle(float *yaw_angle, float *pitch_angle_error)
// {

//   *yaw_angle = VisionRecvData.yaw_angle;
//   *pitch_angle_error = VisionRecvData.pitch_angle/pitch_para;
// }


// /**
//   * @brief  判断是否识别到装甲板
//   * @param  void
//   * @retval TRUE识别到   FALSE未识别到
//   * @attention  为自瞄做准备
//   */
// bool_t vision_if_find_target(void)
// {
//   return if_identify_target;
// }



