#include "Serialplot.h"
void Serialplot::init(UART_HandleTypeDef *huart) {
    // 初始化帧尾
    vofa_frame.tail[0] = 0x00;
    vofa_frame.tail[1] = 0x00;
    vofa_frame.tail[2] = 0x80;
    vofa_frame.tail[3] = 0x7f;

    // 初始化UART
    UART_Init(huart, NULL, 0); // 不需要接收缓冲区
}

void Serialplot::send(float*(&a), float*(&b)) {
    // 填充数据
vofa_frame.fdata[0] = *a;
vofa_frame.fdata[1] = *b;
    // 发送数据
    HAL_UART_Transmit(SERIALPLOT_UART, (uint8_t*)&vofa_frame, sizeof(vofa_frame), 0xffff);
}

