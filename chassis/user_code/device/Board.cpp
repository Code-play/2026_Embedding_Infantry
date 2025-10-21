#include "Board.h"
#include "VT13.h"



extern VT13 vt13;

//初始化板间通讯

void Board::init(){
    UART_Init(BOARD_UART, this->Rx_Buffer, DOWN_BOARD_RX_BUFFER_SIZE);
}

void Board::send(){
    pack();
    UART_Send_Data(BOARD_UART, this->Tx_Buffer, DOWN_BOARD_TX_BUFFER_SIZE);
}

void Board::unpack()
{
    if(this->Rx_Buffer[0] == 0xa9 && this->Rx_Buffer[1] == 0x53) 
    {
        // 验证CRC16校验
        if(verify_CRC16_check_sum(this->Rx_Buffer, 19)) 
        {
            // 解析通道0值
            vt13.vt13_rc_ctrl.rc.ch[0] = (this->Rx_Buffer[2] | (this->Rx_Buffer[3] << 8));
            // 解析通道1值
            vt13.vt13_rc_ctrl.rc.ch[1] = (this->Rx_Buffer[4] | (this->Rx_Buffer[5] << 8));
            // 解析通道2值
            vt13.vt13_rc_ctrl.rc.ch[2] = (this->Rx_Buffer[6] | (this->Rx_Buffer[7] << 8));
            // 解析通道3值
            vt13.vt13_rc_ctrl.rc.ch[3] = (this->Rx_Buffer[8] | (this->Rx_Buffer[9] << 8));
            
            // 解析模式开关值
            vt13.vt13_rc_ctrl.rc.mode_sw = this->Rx_Buffer[10];
            // 解析停止按钮值
            vt13.vt13_rc_ctrl.rc.stop = this->Rx_Buffer[11];
            // 解析左按钮值
            vt13.vt13_rc_ctrl.rc.left_button = this->Rx_Buffer[12];
            // 解析右按钮值
            vt13.vt13_rc_ctrl.rc.right_button = this->Rx_Buffer[13];
            
            // 解析拨轮值
            vt13.vt13_rc_ctrl.rc.wheel = (this->Rx_Buffer[14] | (this->Rx_Buffer[15] << 8));
            // 解析扳机值
            vt13.vt13_rc_ctrl.rc.shutter = this->Rx_Buffer[16];
            
            // 解析CRC16校验值
            vt13.vt13_rc_ctrl.crc16 = (this->Rx_Buffer[17] | (this->Rx_Buffer[18] << 8));
        }
}
}

void Board::pack()
{
 
}



