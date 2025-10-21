#include "Board.h"
#include "VT13.h"
#include "CRC8_CRC16.h"

// 声明外部VT13对象
extern VT13 vt13;

void Board::init(){
    UART_Init(BOARD_UART, this->Rx_Buffer, UP_BOARD_RX_BUFFER_SIZE);
}

void Board::send(){
    pack(); // 在发送前打包数据*
    UART_Send_Data(BOARD_UART, this->Tx_Buffer, UP_BOARD_TX_BUFFER_SIZE);
}

void Board::unpack()
{

}

void Board::pack()
{
    // 将VT13遥控器数据打包到发送缓冲区
    // 帧头
    this->Tx_Buffer[0] = 0xa9;
    this->Tx_Buffer[1] = 0x53;
    
    // 打包遥控器通道数据 (按照VT13数据格式)
    // 通道0
    this->Tx_Buffer[2] = vt13.vt13_rc_ctrl.rc.ch[0] & 0xFF;
    this->Tx_Buffer[3] = (vt13.vt13_rc_ctrl.rc.ch[0] >> 8) & 0xFF;
    
    // 通道1
    this->Tx_Buffer[4] = vt13.vt13_rc_ctrl.rc.ch[1] & 0xFF;
    this->Tx_Buffer[5] = (vt13.vt13_rc_ctrl.rc.ch[1] >> 8) & 0xFF;
    
    // 通道2
    this->Tx_Buffer[6] = vt13.vt13_rc_ctrl.rc.ch[2] & 0xFF;
    this->Tx_Buffer[7] = (vt13.vt13_rc_ctrl.rc.ch[2] >> 8) & 0xFF;
    
    // 通道3
    this->Tx_Buffer[8] = vt13.vt13_rc_ctrl.rc.ch[3] & 0xFF;
    this->Tx_Buffer[9] = (vt13.vt13_rc_ctrl.rc.ch[3] >> 8) & 0xFF;
    
    // 模式开关
    this->Tx_Buffer[10] = vt13.vt13_rc_ctrl.rc.mode_sw & 0xFF;
    
    // 停止按钮
    this->Tx_Buffer[11] = vt13.vt13_rc_ctrl.rc.stop & 0xFF;
    
    // 左按钮
    this->Tx_Buffer[12] = vt13.vt13_rc_ctrl.rc.left_button & 0xFF;
    
    // 右按钮
    this->Tx_Buffer[13] = vt13.vt13_rc_ctrl.rc.right_button & 0xFF;
    
    // 拨轮
    this->Tx_Buffer[14] = vt13.vt13_rc_ctrl.rc.wheel & 0xFF;
    this->Tx_Buffer[15] = (vt13.vt13_rc_ctrl.rc.wheel >> 8) & 0xFF;
    
    // 扳机
    this->Tx_Buffer[16] = vt13.vt13_rc_ctrl.rc.shutter & 0xFF;
    
    // 计算并添加CRC16校验
    append_CRC16_check_sum(this->Tx_Buffer, 18);
}