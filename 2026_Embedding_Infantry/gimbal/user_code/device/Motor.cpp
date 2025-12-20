#include "Motor.h"


float yyyh=0;
float yyyyh=0;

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

void DM_Motor::dm_mit_init()
{
    //映射表初始化
    tmp.pmax = 3.14;    //位置范围
    tmp.vmax = 45.0f;   //速度范围
    tmp.tmax = 20.0f;   //力矩范围
    //控制参数初始化
    ctrl.mode = MIT_MODE;
}

// void DM_Motor::dm_ps_init()
// {
//     //映射表初始化
//     tmp.pmax = 3.14;    //位置范围
//     tmp.vmax = 45.0f;   //速度范围
//     tmp.tmax = 20.0f;   //力矩范围
//     //控制参数初始化
//     ctrl.mode = PS_MODE;
// }

void DJI_Motor::update()
{
    //this->gyro_angle = Imu_ptr->gyro * DM_DEG_TO_RAD;
    this->speed = motor_measure->speed_rpm * DJI_RPM_TO_RAD;
    this->encode_angle = ecd_to_angle(motor_measure->ecd);
}
 
fp32 DM_Motor::uint_to_float(int x_int, fp32 x_min, fp32 x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	fp32 span = x_max - x_min;
	fp32 offset = x_min;
	return ((fp32)x_int)*span/((fp32)((1<<bits)-1)) + offset;
}

void DM_Motor::dm_imu_init()
{
    gyro_angle_measure = imu.get_imu_output_info_point();
}

void DM_Motor::update()
{
    this->gyro_angle = gyro_angle_measure->yaw * DM_DEG_TO_RAD;
    this->speed = uint_to_float(motor_measure->v_int, -tmp.vmax, tmp.vmax, 12);
    this->encode_angle = uint_to_float(motor_measure->p_int, -tmp.pmax, tmp.pmax, 16);
}

void DM_Motor::angle_limit(fp32 add, int angle_mode ,int shaft)
{
    if (angle_mode == ENCODE_ANGLE && shaft == YAW)
    {
        yaw_encode_angle_limit(add);
    }
    else if (angle_mode == GYRO_ANGLE && shaft == YAW)
    {
        yaw_gyro_angle_limit(add);
    }
    else if (angle_mode == ENCODE_ANGLE && shaft == PITCH)
    {
        pitch_encode_angle_limit(add);
    }
    else if (angle_mode == GYRO_ANGLE && shaft == PITCH)
    {
        pitch_gyro_angle_limit(add);
    }

}

void DM_Motor::yaw_gyro_angle_limit(fp32 add)
{
     static fp32 angle_set;
     angle_set = gyro_angle_set;
     gyro_angle_set = rad_format(angle_set + add);

}
void DM_Motor::yaw_encode_angle_limit(fp32 add)
{
    encode_angle_set += add;
    //是否超过最大 最小值
    if (encode_angle_set > max_encode_angle)
    {
        encode_angle_set = max_encode_angle;
    }
    else if (encode_angle_set < min_encode_angle)
    {
        encode_angle_set = min_encode_angle;
    }
}   
void DM_Motor::pitch_encode_angle_limit(fp32 add)
{
    encode_angle_set += add;
    //是否超过最大 最小值
    if (encode_angle_set > max_encode_angle)
    {
        direct=-direct;
        encode_angle_set = max_encode_angle;
    }
    else if (encode_angle_set < min_encode_angle)
    {
        direct=-direct;
        encode_angle_set = min_encode_angle;
    }

}

void DM_Motor::pitch_gyro_angle_limit(fp32 add)
{
    //   static fp32 bias_angle;
    // static fp32 angle_set;
    // //当前控制误差角度
    // bias_angle = rad_format(gyro_angle_set - gyro_angle);
    // //云台相对角度+ 误差角度 + 新增角度 如果大于 最大机械角度
    // if (encode_angle + bias_angle + add > max_encode_angle)
    // {
    //     //如果是往最大机械角度控制方向
    //     if (add > 0.0f)
    //     {
    //         // calculate max add_angle
    //         //计算出一个最大的添加角度，
    //         add = max_encode_angle - encode_angle - bias_angle;
    //     }
    // }
    // else if (encode_angle + bias_angle + add < min_encode_angle)
    // {
    //     if (add < 0.0f)
    //     {
    //         add = min_encode_angle - encode_angle - bias_angle;
    //     }
    // }
    // angle_set = gyro_angle_set;
    // gyro_angle_set = rad_format(angle_set + add);
    // //是否超过最大 最小值
    // if (gyro_angle_set > max_gyro_angle)
    // {
    //     direct=-direct;
    //     gyro_angle_set = max_gyro_angle;
    // }
    // else if (gyro_angle_set < min_gyro_angle)
    // {
    //     direct=-direct;
    //     gyro_angle_set = min_gyro_angle;
    // }

}

