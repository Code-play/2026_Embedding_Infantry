#include "Serialplot.h"

#include "gimbal.h"
#include "Communicate.h"

float Serialplot::make_relative_time_seconds(uint32_t timestamp_us, uint32_t &base_timestamp_us, uint8_t &initialized_flag)
{
    if (initialized_flag == 0U)
    {
        base_timestamp_us = timestamp_us;
        initialized_flag = 1U;
    }

    return (float)(timestamp_us - base_timestamp_us) * 1e-6f;
}

void Serialplot::transmit_frame()
{
    if (serialplot_uart == 0)
    {
        return;
    }

    HAL_UART_Transmit(serialplot_uart, (uint8_t *)&vofa_frame, sizeof(vofa_frame), 2U);
}

void Serialplot::init(UART_HandleTypeDef *huart)
{
    serialplot_uart = huart;
    sample_timestamp_base_us = 0U;
    ready_timestamp_base_us = 0U;
    sample_timestamp_initialized = 0U;
    ready_timestamp_initialized = 0U;

    vofa_frame.tail[0] = 0x00;
    vofa_frame.tail[1] = 0x00;
    vofa_frame.tail[2] = 0x80;
    vofa_frame.tail[3] = 0x7f;
}

void Serialplot::send_gimbal_angle_frame()
{
    const float rad_to_deg = 180.0f / 3.14159265358979323846f;
    vofa_frame.fdata[0] = gimbal.gimbal_pitch_motor.gyro_angle_set * rad_to_deg; // pitch target, deg
    vofa_frame.fdata[1] = gimbal.gimbal_pitch_motor.gyro_angle * rad_to_deg;     // pitch actual, deg
    vofa_frame.fdata[2] = gimbal.gimbal_yaw_motor.gyro_angle_set;   // yaw target, rad
    vofa_frame.fdata[3] = gimbal.gimbal_yaw_motor.gyro_angle;       // yaw actual, rad

    transmit_frame();
}
