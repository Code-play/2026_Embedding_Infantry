#include "Board.h"



void Board::init()
{
    // 初始化完成后立即启动DMA接收
    UART_Init(BOARD_UART, this->Rx_Buffer, DOWN_BOARD_RX_BUFFER_SIZE);
}

void Board::send()
{
    UART_Send_Data(BOARD_UART, this->Tx_Buffer, DOWN_BOARD_TX_BUFFER_SIZE);
}

void Board::unpack()
{
    if(this->Rx_Buffer[0] == 0xb9 ) 
    {       
            vt13.last_vt13_rc_ctrl = vt13.vt13_rc_ctrl;
        // 验证CRC16校验
        // if(verify_CRC16_check_sum(this->Rx_Buffer, DOWN_BOARD_RX_BUFFER_SIZE))
        // {
            // 解析遥控器通道值
            vt13.vt13_rc_ctrl.rc.ch[0] = (this->Rx_Buffer[2] | (this->Rx_Buffer[3] << 8));
            vt13.vt13_rc_ctrl.rc.ch[1] = (this->Rx_Buffer[4] | (this->Rx_Buffer[5] << 8));
            vt13.vt13_rc_ctrl.rc.ch[2] = (this->Rx_Buffer[6] | (this->Rx_Buffer[7] << 8));
            vt13.vt13_rc_ctrl.rc.ch[3] = (this->Rx_Buffer[8] | (this->Rx_Buffer[9] << 8));
            
            // 解析模式开关值
            vt13.vt13_rc_ctrl.rc.mode_sw = this->Rx_Buffer[10];
            // 解析停止按钮值
            vt13.vt13_rc_ctrl.rc.stop = this->Rx_Buffer[11];
            // 解析左侧按钮值
            vt13.vt13_rc_ctrl.rc.left_button = this->Rx_Buffer[12];
            // 解析右侧按钮值
            vt13.vt13_rc_ctrl.rc.right_button = this->Rx_Buffer[13];
            
            // 解析拨轮值
            vt13.vt13_rc_ctrl.rc.wheel = (this->Rx_Buffer[14] | (this->Rx_Buffer[15] << 8));
            // 解析快门值
            vt13.vt13_rc_ctrl.rc.shutter = this->Rx_Buffer[16];

            memcpy(&gimbal_data.gimbal_yaw_angle, &this->Rx_Buffer[17], sizeof(float));

            //  // 解析鼠标X轴值
            // vt13.vt13_rc_ctrl.mouse.x = (Rx_Buffer[10] | (Rx_Buffer[11] << 8));
            // // 解析鼠标Y轴值
            // vt13.vt13_rc_ctrl.mouse.y = (Rx_Buffer[12] | (Rx_Buffer[13] << 8));
            // // 解析鼠标Z轴值
            // vt13.vt13_rc_ctrl.mouse.z = (Rx_Buffer[14] | (Rx_Buffer[15] << 8));
            
            // // 解析鼠标左键状态
            // vt13.vt13_rc_ctrl.mouse.press_l = (Rx_Buffer[16] >> 0) & 0x03;
            // // 解析鼠标右键状态
            // vt13.vt13_rc_ctrl.mouse.press_r = (Rx_Buffer[16] >> 2) & 0x03;
            // // 解析鼠标中键状态
            // vt13.vt13_rc_ctrl.mouse.middle = (Rx_Buffer[16] >> 4) & 0x03;
            
            // // 解析键盘值
            // vt13.vt13_rc_ctrl.key.v = (Rx_Buffer[17] | (Rx_Buffer[18] << 8));
        // }
    }
    
    // 清零缓冲区准备下次接收
	//memset(this->Rx_Buffer, 0, DOWN_BOARD_RX_BUFFER_SIZE);
}





