#include "chassis.h"
#include "Communicate.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "user_lib.h"


//底盘模块 对象
Chassis chassis;


uint8_t key_pressed_num_ctrl = 0;

//小陀螺控制数据
fp32 top_angle = 0.0f;
bool_t top_switch = 0;

// 45度角对敌数据
fp32 pisa_angle = 0.0f; //保留45度对敌前的云台相对底盘角度
bool_t pisa_switch = 0;
//超电控制数据
extern bool_t super_cap_switch;


//底盘电机速度环PID       p     i    D     IOUT     OUT
float SPEED_PID[5] = {6000.0f,0.0f,2.0f,2000.0f,6000.0f};

float ENCODE_PID[5] = {0.0f,0.0f,0.0f,0.0f,0.0f};

float GYRO_PID[5] ={ 0.0f,0.0f,0.0f,0.0f,0.0f};

//底盘跟随PID
float FOLLOW_PID[5] = {16.66666f,0.0099999f,666.0f,0.233333f,10.0f};

uint16_t  CHASSIS_CANID[4]={CAN_MOTIVE_FR_MOTOR_ID,CAN_MOTIVE_FL_MOTOR_ID,CAN_MOTIVE_BL_MOTOR_ID,CAN_MOTIVE_BR_MOTOR_ID};

/**
 * @brief          初始化变量，包括pid初始化， 遥控器指针初始化，3508底盘电机指针初始化，云台电机初始化，陀螺仪角度指针初始化
 * @param[out]
 * @retval         none
 */
void Chassis::init()
{
    // //获取遥控器指针
    // chassis_RC = remote_control.get_remote_control_point();
    // last_chassis_RC = remote_control.get_last_remote_control_point();

    chassis_last_key_v = 0;
    
    //设置初试状态机
    chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
    last_chassis_behaviour_mode = chassis_behaviour_mode;

    for(int i=0;i<4;i++){
        chassis_motive_motor[i] = &DJI_Motor(CHASSIS_CANID[i], SPEED_PID, ENCODE_PID, GYRO_PID, can_receive.get_motor_chassis_measure_point(i), 0, DJI_ECD_RANGE);
    }

    const static fp32 chassis_x_order_filter[1] = {CHASSIS_ACCEL_X_NUM};
    const static fp32 chassis_y_order_filter[1] = {CHASSIS_ACCEL_Y_NUM};

    //用一阶滤波代替斜波函数生成
    chassis_cmd_slow_set_vx.init(CHASSIS_CONTROL_TIME, chassis_x_order_filter);
    chassis_cmd_slow_set_vy.init(CHASSIS_CONTROL_TIME, chassis_y_order_filter);

    // //初始化角度Z轴PID
    // fp32 z_angle_pid_parm[5] = {CHASSIS_FOLLOW_GIMBAL_PID_KP, CHASSIS_FOLLOW_GIMBAL_PID_KI, CHASSIS_FOLLOW_GIMBAL_PID_KD, CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT, CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT};
    // chassis_wz_angle_pid.init(PID_ANGLE, z_angle_pid_parm, &chassis_relative_angle, &chassis_relative_angle_set, NULL);
    // chassis_wz_angle_pid.pid_clear();
    //速度限幅设置
    x.min_speed = -NORMAL_MAX_CHASSIS_SPEED_X;
    x.max_speed = NORMAL_MAX_CHASSIS_SPEED_X;

    y.min_speed = -NORMAL_MAX_CHASSIS_SPEED_Y;
    y.max_speed = NORMAL_MAX_CHASSIS_SPEED_Y;

    z.min_speed = -NORMAL_MAX_CHASSIS_SPEED_Z;
    z.max_speed = NORMAL_MAX_CHASSIS_SPEED_Z;

    //更新一下数据
    feedback_update();
}

/**
 * @brief          设置底盘控制模式，主要在'chassis_behaviour_mode_set'函数中改变
 * @param[out]
 * @retval         none
 */
void Chassis::set_mode()
{
    chassis_behaviour_mode_set();
}

/**
 * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
 * @param[out]
 * @retval         none
 */
void Chassis::feedback_update()
{
    //记录上一次遥控器值
    // last_chassis_RC->key.v = chassis_RC->key.v;
    //chassis_last_key_v = chassis_RC->key.v;

    //更新电机数据
    for (uint8_t i = 0; i < 4; ++i)
    {
        chassis_motive_motor[i]->update();
    }

    //更新底盘x, y, z速度值,右手坐标系


    //TODO,理论解释
    x.speed = (-chassis_motive_motor[0]->speed + chassis_motive_motor[1]->speed + chassis_motive_motor[2]->speed - chassis_motive_motor[3]->speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_VX;
    y.speed = (-chassis_motive_motor[0]->speed - chassis_motive_motor[1]->speed + chassis_motive_motor[2]->speed + chassis_motive_motor[3]->speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_VY;
    z.speed = (-chassis_motive_motor[0]->speed - chassis_motive_motor[1]->speed - chassis_motive_motor[2]->speed - chassis_motive_motor[3]->speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_WZ / MOTOR_DISTANCE_TO_CENTER;

    //底盘相对于云台的角度,由云台发送过来 编码器中的角度
    chassis_relative_angle = can_receive.chassis_receive.gimbal_yaw_angle;


}

fp32 move_top_xyz_parm[3] = {1.0, 1.0, 1.3};
fp32 chassis_power_cap_buffer = 0.0f; //电容剩余能量
/**
 * @brief          设置底盘控制设置值, 三运动控制值是通过chassis_behaviour_control_set函数设置的
 * @param[out]
 * @retval         none
 */
void Chassis::set_contorl()
{
    fp32 vx_set = 0.0f, vy_set = 0.0f, angle_set = 0.0f;

    //获取三个控制设置值
    chassis_behaviour_control_set(&vx_set, &vy_set, &angle_set);


    if (chassis_behaviour_mode == CHASSIS_TOP)
    {
        fp32 sin_yaw = 0.0f, cos_yaw = 0.0f;
        //旋转控制底盘速度方向，保证前进方向是云台方向，有利于运动平稳
        sin_yaw = sin(-chassis_relative_angle);
        cos_yaw = cos(-chassis_relative_angle);

        x.speed_set = cos_yaw * vx_set + sin_yaw * vy_set;
        y.speed_set = -sin_yaw * vx_set + cos_yaw * vy_set;

        //设置控制相对云台角度
        chassis_relative_angle_set = rad_format(angle_set)+INIT_YAW_SET;

        //小陀螺模式
        if (top_switch == TRUE)
        {
            z.speed_set = angle_set;
        }
        else
        {
            z.speed_set = 0;
        }

        //速度限幅
        x.speed_set = fp32_constrain(x.speed_set, x.min_speed, x.max_speed);
        y.speed_set = fp32_constrain(y.speed_set, y.min_speed, y.max_speed);
        z.speed_set = fp32_constrain(z.speed_set, z.min_speed, z.max_speed);
        
    }
    else if (chassis_behaviour_mode == CHASSIS_FREE)
    {
        fp32 sin_yaw = 0.0f, cos_yaw = 0.0f;
        //旋转控制底盘速度方向，保证前进方向是云台方向，有利于运动平稳
        sin_yaw = sin(-chassis_relative_angle);
        cos_yaw = cos(-chassis_relative_angle);

        x.speed_set = cos_yaw * vx_set + sin_yaw * vy_set;
        y.speed_set = -sin_yaw * vx_set + cos_yaw * vy_set;
        x.speed_set = fp32_constrain(x.speed_set, x.min_speed, x.max_speed);
        y.speed_set = fp32_constrain(y.speed_set, y.min_speed, y.max_speed);
        z.speed_set = 0;
    }

}

/**
 * @brief          解算数据,并进行pid计算
 * @param[out]
 * @retval         none
 */
void Chassis::solve()
{
    fp32 max_vector = 0.0f, vector_rate = 0.0f;
    fp32 temp = 0.0f;
    fp32 wheel_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f}; //动力电机目标速度


    //TODO 待完善
    //全向运动分解
    chassis_vector_to_mecanum_wheel_speed(wheel_speed);

    for (int i = 0; i < 4; i++)
    {
        chassis_motive_motor[i]->set(wheel_speed[i], SPEED);
        chassis_motive_motor[i]->solve(SPEED);
    }
}



/**
 * @brief         输出电流
 * @param[in]
 * @retval         none
 */
void Chassis::output()
{
    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
    {
        for (int i = 0; i < 4; i++)
        {
            chassis_motive_motor[i]->current_give = 0;
        }
    }

    // can_receive.can_cmd_dji_motor(chassis_motive_motor[0]->current_give, chassis_motive_motor[1]->current_give,
    //                             chassis_motive_motor[2]->current_give, chassis_motive_motor[3]->current_give,CAN_CHASSIS_MOTIVE_ALL_ID);
        can_receive.can_cmd_dji_motor(1000, 1000,
                                1000, 1000,CAN_CHASSIS_MOTIVE_ALL_ID);
}

/**
 * @brief          通过逻辑判断，赋值"chassis_behaviour_mode"成哪种模式
 * @param[in]
 * @retval         none
 */
void Chassis::chassis_behaviour_mode_set()
{
    last_chassis_behaviour_mode = chassis_behaviour_mode;

    // //遥控器设置模式
    // if (switch_is_up(chassis_RC->rc.s[CHASSIS_MODE_CHANNEL])) //右拨杆上 底盘行为 跟随云台
    // {
    //     chassis_behaviour_mode = CHASSIS_TOP;
    // }
    // else if (switch_is_mid(chassis_RC->rc.s[CHASSIS_MODE_CHANNEL])) //右拨杆中 底盘行为 自主运动
    // {
    //     chassis_behaviour_mode = CHASSIS_FREE;
    // }
    // else if (switch_is_down(chassis_RC->rc.s[CHASSIS_MODE_CHANNEL])) //右拨杆下 底盘行为 无力
    // {
    //     chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
    // }

}

/**
 * @brief          设置控制量.根据不同底盘控制模式，三个参数会控制不同运动.在这个函数里面，会调用不同的控制函数.
 * @param[out]     vx_set, 通常控制纵向移动.
 * @param[out]     vy_set, 通常控制横向移动.
 * @param[out]     wz_set, 通常控制旋转运动.
 * @param[in]       包括底盘所有信息.
 * @retval         none
 */
void Chassis::chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set)
{

    if (vx_set == NULL || vy_set == NULL || angle_set == NULL)
    {
        return;
    }

    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
    {
        chassis_zero_force_control(vx_set, vy_set, angle_set);
    }
    else if (chassis_behaviour_mode == CHASSIS_TOP)
    {
        chassis_top_control(vx_set, vy_set, angle_set);
    }
    else if (chassis_behaviour_mode == CHASSIS_FREE)
    {
        chassis_free_control(vx_set, vy_set, angle_set);
    }

    //last_chassis_RC->key.v = chassis_RC->key.v;
}

/**
 * @brief          底盘无力的行为状态机下，底盘模式是raw，故而设定值会直接发送到can总线上故而将设定值都设置为0
 * @author         RM
 * @param[in]      vx_set前进的速度 设定值将直接发送到can总线上
 * @param[in]      vy_set左右的速度 设定值将直接发送到can总线上
 * @param[in]      wz_set旋转的速度 设定值将直接发送到can总线上
 * @retval         返回空
 */
void Chassis::chassis_zero_force_control(fp32 *vx_can_set, fp32 *vy_can_set, fp32 *wz_can_set)
{
    if (vx_can_set == NULL || vy_can_set == NULL || wz_can_set == NULL)
    {
        return;
    }
    *vx_can_set = 0.0f;
    *vy_can_set = 0.0f;
    *wz_can_set = 0.0f;
}




fp32 top_wz_ctrl = TOP_WZ_ANGLE_STAND; //变速小陀螺
uint8_t top_wz_ctrl_i = 0;
/**
 * @brief          底盘跟随云台的行为状态机下，底盘模式是跟随云台角度，底盘旋转速度会根据角度差计算底盘旋转的角速度
 * @author         RM
 * @param[in]      vx_set前进的速度,正值 前进速度， 负值 后退速度
 * @param[in]      vy_set左右的速度,正值 左移速度， 负值 右移速度
 * @param[in]      angle_set底盘与云台控制到的相对角度
 * @retval         返回空
 */
void Chassis::chassis_top_control(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set)
{
    // if (vx_set == NULL || vy_set == NULL || angle_set == NULL)
    // {
    //     return;
    // }

    // //遥控器的通道值以及键盘按键 得出 一般情况下的速度设定值
    // chassis_rc_to_control_vector(vx_set, vy_set);

    // /**************************小陀螺控制输入********************************/
    // //单击F开启和关闭小陀螺
    // if (KEY_CHASSIS_TOP && top_switch == 0) //开启小陀螺
    // {
    //     top_switch = 1;
    // }
    // else if (KEY_CHASSIS_TOP && top_switch == 1) //关闭小陀螺
    // {
    //     top_switch = 0;
    // }

    // if (top_switch == 1)
    // {
    //     if ((fabs(*vx_set) < 0.001) && (fabs(*vy_set) < 0.001))
    //     {
    //         top_angle = TOP_WZ_ANGLE_STAND;//top_wz_ctrl;
    //     }
    //     else
    //         top_angle = 9.0;
    // }
    // else
    // {
    //     top_angle = 0;
    // }

		
    // *angle_set = top_angle;
}

/**
 * @brief          底盘不跟随角度的行为状态机下，底盘模式是不跟随角度，底盘旋转速度由参数直接设定
 * @author         RM
 * @param[in]      vx_set前进的速度,正值 前进速度， 负值 后退速度
 * @param[in]      vy_set左右的速度,正值 左移速度， 负值 右移速度
 * @param[in]      wz_set底盘设置的旋转速度,正值 逆时针旋转，负值 顺时针旋转
 * @param[in]      数据
 * @retval         返回空
 */
void Chassis::chassis_free_control(fp32 *vx_set, fp32 *vy_set, fp32 *wz_set)
{

    if (vx_set == NULL || vy_set == NULL || wz_set == NULL)
    {
        return;
    }

    chassis_rc_to_control_vector(vx_set, vy_set);
    // *wz_set = -CHASSIS_WZ_RC_SEN * chassis_RC->rc.ch[CHASSIS_WZ_CHANNEL];
}



/**
 * @brief          根据遥控器通道值，计算纵向和横移速度
 *
 * @param[out]     vx_set: 纵向速度指针
 * @param[out]     vy_set: 横向速度指针
 * @retval         none
 */
void Chassis::chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set)
{
    // if (vx_set == NULL || vy_set == NULL)
    // {
    //     return;
    // }

    // int16_t vx_channel, vy_channel;
    // fp32 vx_set_channel, vy_set_channel;
    // //死区限制，因为遥控器可能存在差异 摇杆在中间，其值不为0
    // rc_deadband_limit(chassis_RC->rc.ch[CHASSIS_X_CHANNEL], vx_channel, CHASSIS_RC_DEADLINE);
    // rc_deadband_limit(chassis_RC->rc.ch[CHASSIS_Y_CHANNEL], vy_channel, CHASSIS_RC_DEADLINE);

    // vx_set_channel = vx_channel * CHASSIS_VX_RC_SEN;
    // vy_set_channel = vy_channel * -CHASSIS_VY_RC_SEN;

    // //键盘控制
    // if (KEY_CHASSIS_FRONT)
    // {
    //     vx_set_channel = x.max_speed;
    // }
    // else if (KEY_CHASSIS_BACK)
    // {
    //     vx_set_channel = x.min_speed;
    // }

    // if (KEY_CHASSIS_LEFT)
    // {
    //     vy_set_channel = y.max_speed;
    // }
    // else if (KEY_CHASSIS_RIGHT)
    // {
    //     vy_set_channel = y.min_speed;
    // }

    // //一阶低通滤波代替斜波作为底盘速度输入
    // chassis_cmd_slow_set_vx.first_order_filter_cali(vx_set_channel);
    // chassis_cmd_slow_set_vy.first_order_filter_cali(vy_set_channel);

    // //停止信号，不需要缓慢加速，直接减速到零
    // if (vx_set_channel < CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN && vx_set_channel > -CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN)
    // {
    //     chassis_cmd_slow_set_vx.out = 0.0f;
    // }

    // if (vy_set_channel < CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN && vy_set_channel > -CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN)
    // {
    //     chassis_cmd_slow_set_vy.out = 0.0f;
    // }

    // *vx_set = chassis_cmd_slow_set_vx.out;
    // *vy_set = chassis_cmd_slow_set_vy.out;
}

/**
 * @brief          四个麦轮速度是通过三个参数计算出来的
 * @param[in]      vx_set: 纵向速度
 * @param[in]      vy_set: 横向速度
 * @param[in]      wz_set: 旋转速度
 * @param[out]     wheel_speed: 四个麦轮速度
 * @retval         none
 */
void Chassis::chassis_vector_to_mecanum_wheel_speed(fp32 wheel_speed[4])
{

    // normal
    //旋转的时候， 由于云台靠前，所以是前面两轮 0 ，1 旋转的速度变慢， 后面两轮 2,3 旋转的速度变快
    //  wheel_speed[0] = -x.speed_set - y.speed_set + (CHASSIS_WZ_SET_SCALE - 1.0f) * MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    //  wheel_speed[1] = x.speed_set - y.speed_set + (CHASSIS_WZ_SET_SCALE - 1.0f) * MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    //  wheel_speed[2] = x.speed_set + y.speed_set + (-CHASSIS_WZ_SET_SCALE - 1.0f) * MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    //  wheel_speed[3] = -x.speed_set + y.speed_set + (-CHASSIS_WZ_SET_SCALE - 1.0f) * MOTOR_DISTANCE_TO_CENTER * z.speed_set;

    wheel_speed[0] = -x.speed_set - y.speed_set - MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    wheel_speed[1] = x.speed_set - y.speed_set - MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    wheel_speed[2] = x.speed_set + y.speed_set - MOTOR_DISTANCE_TO_CENTER * z.speed_set;
    wheel_speed[3] = -x.speed_set + y.speed_set - MOTOR_DISTANCE_TO_CENTER * z.speed_set;
}

