#include "Motor.h"

fp32 yyh=0.0f;
Motor::Motor(uint16_t motor_id): motor_id(motor_id)
    {
        this->speed=0;
        this->speed_set=0;

        this->encode_angle=0;
        this->encode_angle_set=0;

        this->gyro_angle=0;
        this->gyro_angle_set=0;
    }

void Motor::update()
{
}

void Motor::set(float set, uint8_t mode)
{
    switch (mode)
    {
    case SPEED:
        this->speed_set = set;
        break;
    case ENCODE_ANGLE:
        this->encode_angle_set = set;
        break;
    case GYRO_ANGLE:
        this->gyro_angle_set = set;
        break;
    default:
        break;
    }
}

void Motor::solve(uint8_t mode)
{
    switch (mode)
    {
    case SPEED:
        current_give = speed_pid.pid_calc();
        yyh=current_give;

        break;
    case ENCODE_ANGLE:
        speed_set = encode_angle_pid.pid_calc();
        current_give = speed_pid.pid_calc();
        break;
    case GYRO_ANGLE:
        speed_set = gyro_angle_pid.pid_calc();
        current_give = speed_pid.pid_calc();
        break;
    default:
        break;
    }
}



fp32 DJI_Motor::ecd_to_angle(uint16_t ecd)
{
    uint16_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > max_ecd/2)
    {
        relative_ecd -= max_ecd;
    }
    else if (relative_ecd < -max_ecd/2)
    {
        relative_ecd += max_ecd;
    }

    return relative_ecd * 2 * PI / max_ecd;
}

void DJI_Motor::update()
{
    this->speed = motor_measure->speed_rpm * CHASSIS_MOTOR_RPM_TO_VECTOR;
    this->encode_angle = ecd_to_angle(motor_measure->ecd);
}

