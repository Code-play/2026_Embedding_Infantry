/**
  ****************************(C) COPYRIGHT 2016 DJI****************************
  * @file       remote_control.c/h
  * @brief      遥控器处理，遥控器是通过类似SBUS的协议传输，利用DMA传输方式节约CPU
  *             资源，利用串口空闲中断来拉起处理函数，同时提供一些掉线重启DMA，串口
  *             的方式保证热插拔的稳定性。
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2016 DJI****************************
  */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include "struct_typedef.h"
#include "main.h"
#include "bsp_uart.h"
#include "ws2812.h"

#define UART_DT7 UART5
#define DT7_RX_BUFFER_SIZE 18
#define DT7_UART (&huart5)
//遥控器出错数据上限
#define RC_CHANNAL_ERROR_VALUE 700

#define SBUS_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 18u

#define RC_CH_VALUE_MIN ((uint16_t)364)
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP ((uint16_t)1)
#define RC_SW_MID ((uint16_t)3)
#define RC_SW_DOWN ((uint16_t)2)
#define switch_is_down(s) (s == RC_SW_DOWN)
#define switch_is_mid(s) (s == RC_SW_MID)
#define switch_is_up(s) (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B ((uint16_t)1 << 15)

typedef struct {
    int16_t ch[5];      // 遥控 5 路通道
    uint8_t s[2];     // 开关/拨杆
} Rc;

typedef struct {
    int16_t x, y, z;    // 鼠标位移
    uint8_t press_l;
    uint8_t press_r;
} Mouse;

typedef struct {
    uint16_t v;      // 键值按位编码
} Key;

typedef struct {
    Rc   rc;
    Mouse mouse;
    Key   key;
} RC_Ctrl;              // 程序内部使用

/*-----相比于官方的版本,将宏定义布尔值转化为可传参的函数,方便不同任务内的遥控器调用按键--*/
//是否按下鼠标
bool_t if_mouse_pessed(const RC_Ctrl *_rc_ctrl, char mouse_num);
//是否单击鼠标
bool_t if_mouse_singal_pessed(const RC_Ctrl *_rc_ctrl, const RC_Ctrl *_last_rc_ctrl, char mouse_num);
//是否按下对应按键
bool_t if_key_pessed(const RC_Ctrl *_rc_ctrl, char key_num);
//是否单击对于按键
bool_t if_key_singal_pessed(const RC_Ctrl *_rc_ctrl, const RC_Ctrl *_last_rc_ctrl, char key_num);
/* ----------------------- Internal Data ----------------------------------- */



extern uint8_t DT7_Rx_Buffer[DT7_RX_BUFFER_SIZE];

class DT7
{
public:
    RC_Ctrl rc_ctrl;
    RC_Ctrl last_rc_ctrl;
    
    //数据接收
    uint8_t *Rx_Buffer;
    uint16_t Rx_Buffer_Size;

    //初始化
    void init(UART_HandleTypeDef *huart,uint8_t *Rx_buf,uint16_t Rx_buf_size);

    const RC_Ctrl *get_remote_control_point();
    RC_Ctrl *get_last_remote_control_point();

    void unpack();

    

};



#endif
