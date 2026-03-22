#include "Referee.h"

Referee referee;

void Referee::unpack_from_can(const uint8_t data[13])
{
    if (data == 0)
    {
        return;
    }

    // 0: 高4位为颜色，低4位为比赛进程
    this->color = (data[0] >> 4) & 0x0F;
    this->game_progress = data[0] & 0x0F;

    // 1-2: 当前血量 (低八位在前，高八位在后)
    this->current_HP = (uint16_t)(data[1] | (data[2] << 8));
    //3-4: 底盘功率限制 (低八位在前，高八位在后)
    this->chassis_power_limit = (uint16_t)(data[3] | (data[4] << 8));
    //5-6: 底盘缓冲能量
    this->chassis_power_buffer = (uint16_t)(data[5] | (data[6] << 8));
    // 7-8: 17mm枪管热量 (低八位在前，高八位在后)
    this->shooter_17mm_heat = (uint16_t)(data[7] | (data[8] << 8));


    // 9: 射频
    this->launching_frequency = data[9];

    // 10-11: 射速 (发送端乘了100，这里除以100.0f还原为float)
    uint16_t speed_int = (uint16_t)(data[10] | (data[11] << 8));
    this->initial_speed = (float)speed_int / 100.0f;

    // 12: robot_hurt 扩展字节，低4位为armor_id，高4位为扣血原因
    this->armor_id = data[12] & 0x0F;
    this->HP_deduction_reason = (data[12] >> 4) & 0x0F;
}
