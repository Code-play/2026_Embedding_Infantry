#ifndef MOTOR_H
#define MOTOR_H

#include "Can_receive.h"
#include "Pid.h"

#define SPEED 0
#define ENCODE_ANGLE 1
#define GYRO_ANGLE 2



#define DJI_RPM_TO_RAD 0.1047f //2*PI/60
/*
电机父类
分析所有电机，共性如下
控制所需属性
1.canid
2.pid
3.速度及目标
4.角度及目标
5.电流值


控制所需函数
1.更新数据
2.设置目标
3.求解


*/


class Motor
{
public:

    Motor(){}
    Motor(uint16_t motor_id,const float * speed_pid_parm,const float * encode_angle_pid_parm,const float * gyro_angle_pid_parm);

    //MST canID
    uint16_t motor_id;

    //speed_PID
    Pid speed_pid;
    //gyro_angle_PID
    Pid gyro_angle_pid;
    //encode_angle_PID
    Pid encode_angle_pid;

    //speed & speed_set rad/s
    float speed;
    float speed_set;

    //encode_angle & encode_angle_set  rad
    float encode_angle;
    float encode_angle_set;

    //gyro_angle & gyro_angle_set rad
    float gyro_angle;
    float gyro_angle_set;

     float current_give;
    
    // update the data  & set the mode &slove the pid
    void update();
    void set(float set,uint8_t mode);
    void solve(uint8_t mode);
    
                                                                                                                        

};

class DJI_Motor : public Motor
{
public:

    //the zero point ecd
    uint16_t offset_ecd;

    //the whole ecd
    uint16_t max_ecd;
    DJI_Motor(){}
    const dji_motor_measure_t *motor_measure;
    DJI_Motor(uint8_t motor_id,const float * speed_pid_parm,const float * encode_angle_pid_parm,const float * gyro_angle_pid_parm,const dji_motor_measure_t* motor_measure,uint16_t offset_ecd,uint16_t max_ecd):
    Motor(motor_id, speed_pid_parm, encode_angle_pid_parm, gyro_angle_pid_parm),motor_measure(motor_measure),offset_ecd(offset_ecd),max_ecd(max_ecd){}
    fp32 ecd_to_angle(uint16_t ecd);

    void update();

};







#endif

