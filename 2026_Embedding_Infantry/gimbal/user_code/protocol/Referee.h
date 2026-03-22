#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"

class Referee
{
public:
    uint8_t color;                  // 己方颜色 0为红 1为蓝
    uint8_t game_progress;          // 比赛进程
    uint16_t current_HP;            // 机器人当前血量
    uint16_t shooter_17mm_heat;     // 枪管当前热量
    uint16_t chassis_power_limit;   // 底盘功率限制
    uint16_t chassis_power_buffer;  // 底盘缓冲能量 
    uint16_t launching_frequency;   // 当前射频
    float initial_speed;            // 当前射速
    uint8_t armor_id;               //装甲板id
    uint8_t HP_deduction_reason;    //扣血原因

    void unpack_from_can(const uint8_t data[13]);
};

extern Referee referee;

#endif
