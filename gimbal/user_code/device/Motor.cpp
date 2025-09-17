#include "Motor.h"


Motor::Motor(uint16_t motor_id,const float * speed_pid_parm,const float * encode_angle_pid_parm,const float * gyro_angle_pid_parm,const Imu* imu_ptr): 
    speed_pid(PID_SPEED, speed_pid_parm, &speed, &speed_set),encode_angle_pid(PID_ANGLE, encode_angle_pid_parm, &encode_angle, &encode_angle_set),
    gyro_angle_pid(PID_ANGLE, gyro_angle_pid_parm, &gyro_angle, &gyro_angle_set),motor_id(motor_id),imu_ptr(imu_ptr)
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
    this->gyro_angle = Imu_ptr->gyro * DM_DEG_TO_RAD;
    this->speed = motor_measure->speed_rpm * DJI_RPM_TO_RAD;
    this->encode_angle = ecd_to_angle(motor_measure->ecd);
}
 
DM_Motor::DM_Motor(uint8_t motor_id,const float * speed_pid_parm,const float * encode_angle_pid_parm,const float * gyro_angle_pid_parm,const dm_motor_measure_t* motor_measure,esc_inf_t tmp,const Imu* imu_ptr = nullptr):
    Motor(motor_id, speed_pid_parm, encode_angle_pid_parm, gyro_angle_pid_parm,imu_ptr),motor_measure(motor_measure),tmp(tmp)
    {
        
    }

void DM_Motor::update()
{
    this->gyro_angle = Imu_ptr->gyro * DM_DEG_TO_RAD;
    this->speed = uint_to_float(motor_measure->v_int, -this->tmp.vmax, this->tmp.vmax, 12);
    this->encode_angle = uint_to_float(motor_measure->p_int, -this->tmp.pmax, this->tmp.pmax, 16);
}