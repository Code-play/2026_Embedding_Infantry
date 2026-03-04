#include "Referee.h"

Referee referee;

void Referee::unpack_from_can(uint8_t data[8])
{
    // 0: 高4位为颜色，低4位为比赛进程
    this->color = (data[0] >> 4) & 0x0F;
    this->game_progress = data[0] & 0x0F;

    // 1-2: 当前血量 (低八位在前，高八位在后)
    this->current_HP = (uint16_t)(data[1] | (data[2] << 8));

    // 3-4: 17mm枪管热量 (低八位在前，高八位在后)
    this->shooter_17mm_heat = (uint16_t)(data[3] | (data[4] << 8));

    // 5: 射频
    this->launching_frequency = data[5];

    // 6-7: 射速 (发送端乘了100，这里除以100.0f还原为float)
    uint16_t speed_int = (uint16_t)(data[6] | (data[7] << 8));
    this->initial_speed = (float)speed_int / 100.0f;
}
