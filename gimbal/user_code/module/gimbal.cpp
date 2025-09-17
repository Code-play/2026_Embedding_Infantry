#include "Gimbal.h"



//自瞄相关数据
bool_t auto_switch = 0; //自瞄开关

//云台模块 对象
Gimbal gimbal;
//IMU模块 对象
Imu imu(&hfdcan2, 0x01, 0x11); //IMU模块CAN ID 0X01 MASTER_ID 0X11（暂未确认）

/**
 * @brief          初始化云台
 * @Author         WSJ
 */
void Gimbal::init()
{
    /*---------------------------遥控器---------------------------------*/
    //遥控器数据指针获取
    gimbal_RC = remote_control.get_remote_control_point();
    last_gimbal_RC = remote_control.get_last_remote_control_point();
    //初始化上一次的遥控器按键值
    gimbal_last_key_v = gimbal_RC->key.v;

    /*------------------------云台状态机初始化----------------------------*/
    //初始化初始状态为无力模式
    gimbal_mode = GIMBAL_ZERO_FORCE;
    last_gimbal_mode = gimbal_mode;

    /*--------------------------滤波值初始化-----------------------------*/
    const static fp32 gimbal_yaw_high_pass_filter_para[1] = {GIMBAL_ACCEL_YAW_NUM};
    const static fp32 gimbal_pitch_high_pass_filter_para[1] = {GIMBAL_ACCEL_PITCH_NUM};
    //一阶高通滤波初始化
    gimbal_yaw_high_pass_filter.init(GIMBAL_CONTROL_TIME, gimbal_yaw_high_pass_filter_para);
    gimbal_pitch_high_pass_filter.init(GIMBAL_CONTROL_TIME, gimbal_pitch_high_pass_filter_para);

    /*--------------------------Flag变量初始化----------------------------*/
    //云台自锁Flag初始化
    gimbal_stop_flag = false;
    //更新云台数据
    feedback_update();
}

/*
 * @brief          更新云台数据
 * @Author         WSJ
 */
void Gimbal::feedback_update()
{
    //按键数据更新
    key_state_update();
    //模式切换数据保存
    mode_change_save();
    last_gimbal_mode = gimbal_mode;
    gimbal_data_update();
}
/**
 * @brief          模式切换数据保存
 * @Author         WSJ
 */
void Gimbal::mode_change_save()
{
    //切入底盘跟随云台模式
    if (last_gimbal_mode != GIMBAL_CHASSIS && gimbal_mode == GIMBAL_CHASSIS)
    {
        
        gimbal_yaw_motor.gyro_angle_set = gimbal_yaw_motor.gyro_angle;
        gimbal_pitch_motor.gyro_angle_set = gimbal_pitch_motor.gyro_angle;
        gimbal_pitch_motor.encode_angle_set = gimbal_pitch_motor.encode_angle;
    }
    //切入自由控制模式
    else if (last_gimbal_mode != GIMBAL_FREE && gimbal_mode == GIMBAL_FREE)
    {
        
        gimbal_yaw_motor.encode_angle_set = gimbal_yaw_motor.encode_angle;
        gimbal_pitch_motor.encode_angle_set = gimbal_pitch_motor.encode_angle;
    }
    else if(last_gimbal_mode != GIMBAL_TO_MID && gimbal_mode == GIMBAL_TO_MID)
    {
        can_receive.ENABLE_DM_Motor_mode(gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode);
    }
}
/**
 * @brief          云台数据计算更新
 * @Author         WSJ
 */
void Gimbal::gimbal_data_update()
{
    //pitch轴电机数据更新
    gimbal_pitch_motor.update();
    //yaw轴电机数据更新
    gimbal_yaw_motor.update();
}

/**
 * @brief          按键数据更新
 * @Author         WSJ
 */
void Gimbal::key_state_update()
{
    /*--------------------------按键状态更新------------------------------*/
    //获取上一次的按键状态
    gimbal_last_key_v = gimbal_RC->key.v;
    last_press_r = press_r;
    press_r = gimbal_RC->mouse.press_r;
    press_l = gimbal_RC->mouse.press_l;
    is_shoot=false;
    //鼠标右键长按计时
    if (press_r)
    {
        if (press_r_time < PRESS_R_LONG_TIME)
        {
            press_r_time++;
        }
    }
    else
    {
        press_r_time = 0;
    }

    //鼠标左键长按计时
    if (press_l)
    {
        press_l_time++;
    }
    else
    {
        press_l_time = 0;
    }
    if(press_l_time>50){
        is_shoot=true;
    }

    press_stop = if_key_pessed(gimbal_RC->key.v, KEY_PRESSED_STOP_GIMBAL);

    //长按自锁按键长按计时
    if (press_stop)
    {
        if (press_stop_time < PRESS_STOP_LONG_TIME)
        {
            press_stop_time++;
        }
    }
    else
    {
        press_stop_time = 0;
    }

    if (press_stop && gimbal_stop_flag == true) //单击自锁按键并且开启完毕
    {
        gimbal_stop_flag = false;
    }
    if (press_stop_time == PRESS_STOP_LONG_TIME && gimbal_stop_flag == false) //长按自锁按键并且关闭完毕
    {
        gimbal_stop_flag = true;
    }

    if (gimbal_RC->rc.ch[4] > 500)
    {
        gimbal_stop_flag = true;
    }
    else
    {
        gimbal_stop_flag = false;
    }
    //更新按键状态
    last_gimbal_RC->key.v = gimbal_RC->key.v;
}




/**
 * @brief          设置云台控制模式,主要在'behaviour_mode_set'函数中改变
 * @Author         WSJ
 */
void Gimbal::set_mode()
{
    //记录上一次的模式
    last_gimbal_mode = gimbal_mode;

    //归中模式
    if (gimbal_mode == GIMBAL_TO_MID)
    {
        if (!gimbal_to_mid())
        {
            return;
        }
    }
    //拨杆改变模式(在这里修改拨杆值对应的模式)
    switch_control();
    //判断进入to_mid状态机
    if (last_gimbal_mode == GIMBAL_ZERO_FORCE && gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        gimbal_mode = GIMBAL_TO_MID;
    }
    //判断退出了to_mid状态机,开启陀螺仪
    if (last_gimbal_mode == GIMBAL_TO_MID && gimbal_mode != GIMBAL_TO_MID)
    {
        gimbal_imu_open_flag = true;
    }

#if GIMBAL_FRIC_OPEN_PITCH_UP
    pitch_up_control();
#endif
}

/**
 * @brief          云台归中
 * @Author         WSJ
 * @return         完成返回true
 */
bool_t Gimbal::gimbal_to_mid()
{
    static uint16_t init_time = 0;
    static uint16_t init_stop_time = 0;
    init_time++;

    if ((fabs(gimbal_yaw_motor.encode_angle - YAW_TO_MID_SET) < GIMBAL_TO_MID_ERROR &&
         fabs(gimbal_pitch_motor.encode_angle - PITCH_TO_MID_SET) < GIMBAL_TO_MID_ERROR))
    {
        if (init_stop_time < GIMBAL_TO_MID_STOP_TIME)
        {
            init_stop_time++;
        }
    }
    else
    {
        if (init_time < GIMBAL_TO_MID_TIME)
        {
            init_time++;
        }
    }

    //超过初始化最大时间，或者已经稳定到中值一段时间，退出初始化状态开关打下档，或者掉线
    if (init_time < GIMBAL_TO_MID_TIME && init_stop_time < GIMBAL_TO_MID_STOP_TIME &&
        !switch_is_down(gimbal_RC->rc.s[GIMBAL_MODE_CHANNEL]))
    {
        return false;
    }
    else
    {
        init_stop_time = 0;
        init_time = 0;
        return true;
    }
}
/**
 * @brief          拨杆控制模式
 * @Author         WSJ
 */
void Gimbal::switch_control()
{
    if (switch_is_up(gimbal_RC->rc.s[GIMBAL_MODE_CHANNEL]))
    {
        gimbal_mode = GIMBAL_CHASSIS;
    }
    else if (switch_is_mid(gimbal_RC->rc.s[GIMBAL_MODE_CHANNEL]))
    {
        gimbal_mode = GIMBAL_FREE;
    }
    else if (switch_is_down(gimbal_RC->rc.s[GIMBAL_MODE_CHANNEL]))
    {
        gimbal_mode = GIMBAL_ZERO_FORCE;
    }
}

/**
 * @brief          设置云台控制设定值，控制值是通过behaviour_control_set函数设置的
 * @retval         none
 * Author          summerpray
 */
void Gimbal::set_control()
{
    //增加值add
    fp32 add_yaw_angle = 0.0f;
    fp32 add_pitch_angle = 0.0f;

    if (gimbal_mode == GIMBAL_TO_MID)//初始
    {
        gimbal_yaw_motor.encode_angle_set = YAW_TO_MID_SET;
        gimbal_pitch_motor.encode_angle_set = PITCH_TO_MID_SET;
    }
    else if (gimbal_mode == GIMBAL_CHASSIS)
    {
        //底盘跟随模式控制量计算
        gimbal_chassis_control(&add_yaw_angle, &add_pitch_angle);//自瞄在这里，比下面多一个掉头控制，其他跟free一样
        //底盘跟随模式下yaw使用陀螺仪控制,pitch使用陀螺仪控制
        gimbal_yaw_motor.angle_limit(add_yaw_angle, GYRO);
        gimbal_pitch_motor.angle_limit(add_pitch_angle, ENCODE);
    }
    else if (gimbal_mode == GIMBAL_FREE)
    {
        //自由模式控制量计算
        gimbal_free_control(&add_yaw_angle, &add_pitch_angle);//遥控器决定云台怎么动
        //自由模式下yaw和pitch角度都由编码器控制
        gimbal_yaw_motor.angle_limit(add_yaw_angle, ENCODE);
        gimbal_pitch_motor.angle_limit(add_pitch_angle, ENCODE);
    }
}

/**
 * @brief          云台初始化控制，电机是编码角度控制，云台先抬起pitch轴，后旋转yaw轴
 * @param[out]     yaw轴角度控制，为角度的增量 单位 rad
 * @param[out]     pitch轴角度控制，为角度的增量 单位 rad
 * @retval         返回空
 */
void Gimbal::gimbal_to_mid_control(fp32 *yaw, fp32 *pitch)
{
    if (yaw == NULL || pitch == NULL)
    {
        return;
    }

    //使用自己的写法 摒弃了初始化时使用陀螺仪数据
    //初始化状态控制量计算
    if (fabs(PITCH_TO_MID_SET - gimbal_pitch_motor.encode_angle) > GIMBAL_TO_MID_ERROR)
    {
        *pitch = (PITCH_TO_MID_SET - gimbal_pitch_motor.encode_angle) * GIMBAL_TO_MID_PITCH_SPEED;
        *yaw = 0.0f;
    }
    else
    {
        *pitch = (PITCH_TO_MID_SET - gimbal_pitch_motor.encode_angle) * GIMBAL_TO_MID_PITCH_SPEED;
        *yaw = (YAW_TO_MID_SET - gimbal_yaw_motor.encode_angle) * GIMBAL_TO_MID_YAW_SPEED;
    }
}

/**
 * @brief          遥控器的死区判断，因为遥控器的拨杆在中位的时候，不一定为0，
 * @param          输入的遥控器值
 * @param          输出的死区处理后遥控器值
 * @param          死区值
 */
#define rc_deadband_limit(input, output, dealine)        
    {                                                    
        if ((input) > (dealine) || (input) < -(dealine)) 
        {                                                
            (output) = (input);                          
        }                                                
        else                                             
        {                                                
            (output) = 0;                                
        }                                                
    }

/**
 * @brief          云台陀螺仪控制，电机是陀螺仪角度控制，
 * @param[out]     yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[out]     pitch:pitch轴角度控制，为角度的增量 单位 rad
 * @retval         none
 */

void Gimbal::gimbal_chassis_control(fp32 *yaw, fp32 *pitch)
{
    if (yaw == NULL || pitch == NULL)
    {
        return;
    }

    //长按右键 打开自瞄 松开关闭自瞄
    if (press_r_time == PRESS_R_LONG_TIME && auto_switch == FALSE)
    {

        auto_switch = TRUE;
    }
    else if (press_r_time != PRESS_R_LONG_TIME && auto_switch == TRUE)
    {

        auto_switch = FALSE;
    }
#if GIMABL_VISION_DEBUG
		    update_auto_pid();
        auto_switch = TRUE;
#endif
    //当在自瞄模式下且识别到目标,云台控制权交给mini pc
    if ( vision_if_find_target() == TRUE&&auto_switch==true)
    {
        vision_error_angle(&(gimbal_yaw_motor.gyro_angle_set), pitch); //获取yaw 和 pitch的偏移量
        
        *yaw=0;
    }
    else
    {
        static int16_t yaw_channel = 0, pitch_channel = 0;//只定义一次
        //死区限制
        rc_deadband_limit(gimbal_RC->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
        rc_deadband_limit(gimbal_RC->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

        *yaw = yaw_channel * YAW_RC_SEN + gimbal_RC->mouse.x * YAW_MOUSE_SEN;
        *pitch = pitch_channel * PITCH_RC_SEN + gimbal_RC->mouse.y * PITCH_MOUSE_SEN;

    }
    //云台自锁功能
    if (gimbal_stop_flag)
    {
        *yaw = 0;
        *pitch = 0;
    }

#if GIMBAL_HIGH_PASS_FILTER
    //一阶高通滤波作为云台角度输入减缓小范围漂移
    gimbal_yaw_high_pass_filter.first_high_pass_filter_cali(*yaw);
    gimbal_pitch_high_pass_filter.first_high_pass_filter_cali(*pitch);

    *yaw = gimbal_yaw_high_pass_filter.out;
    *pitch = gimbal_pitch_high_pass_filter.out;
#endif

    last_gimbal_RC->key.v = gimbal_RC->key.v;
}

/**
 * @brief          云台编码值控制，电机是相对角度控制，
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @retval         none
 */
void Gimbal::gimbal_free_control(fp32 *yaw, fp32 *pitch)
{
    if (yaw == NULL || pitch == NULL)
    {
        return;
    }

    //遥控器交互
    static int16_t yaw_channel = 0, pitch_channel = 0;

    rc_deadband_limit(gimbal_RC->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    rc_deadband_limit(gimbal_RC->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

    *yaw = yaw_channel * YAW_RC_SEN + gimbal_RC->mouse.x * YAW_MOUSE_SEN;
    *pitch = pitch_channel * PITCH_RC_SEN + gimbal_RC->mouse.y * PITCH_MOUSE_SEN;
}

/**
 * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @retval         none
 */
void Gimbal::gimbal_motionless_control(fp32 *yaw, fp32 *pitch)
{
    if (yaw == NULL || pitch == NULL)
    {
        return;
    }
    *yaw = 0.0f;
    *pitch = 0.0f;
}

/***************************(C) GIMBAL control *******************************/

/***************************(C)  MOTOR control *******************************/
/**
 * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
 * @retval         none
 * @Author         summerpray
 */
void Gimbal::solve()
{
    if (gimbal_mode == GIMBAL_TO_MID)
    {
        //归中模式下yaw和pitch角度都由编码器控制
        gimbal_yaw_motor.motor_encode_angle_control();
        gimbal_pitch_motor.motor_encode_angle_control();
        gimbal_yaw_motor.current_set=0;
    }
    else if (gimbal_mode == GIMBAL_CHASSIS)
    {
        //底盘跟随模式下yaw使用陀螺仪控制,pitch使用陀螺仪控制
        gimbal_yaw_motor.motor_gyro_angle_control();
        gimbal_pitch_motor.motor_encode_angle_control();
    }
    else if (gimbal_mode == GIMBAL_FREE)
    {
        //自由模式下yaw和pitch角度都由编码器控制
        gimbal_yaw_motor.motor_encode_angle_control();
        gimbal_pitch_motor.motor_encode_angle_control();
    }
}

/**
 * @brief         输出电流
 * @retval         none
 * @Author         summerpray
 */
void Gimbal::output()
{

//根据电机正反转,调解电流发送
#if YAW_TURN
    gimbal_yaw_motor.current_give = 0.001*(gimbal_yaw_motor.current_set);
#else
    gimbal_yaw_motor.current_give = -0.001*(gimbal_yaw_motor.current_set);
#endif
#if PITCH_TURN
    gimbal_pitch_motor.current_give = (int16_t)(gimbal_pitch_motor.current_set);
#else
    gimbal_pitch_motor.current_give = (int16_t)(gimbal_pitch_motor.current_set);
#endif

    if (gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        gimbal_yaw_motor.current_give = 0;
        gimbal_pitch_motor.current_give = 0;
        can_receive.DISABLE_DM_Motor_mode(gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode);
    }
    else{
        while(gimbal_yaw_motor.motor_measure->state==0){
            can_receive.ENABLE_DM_Motor_mode(gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode);
        }
    }

//电流控制
#if !GIMBAL_YAW_MOTOR_HAVE_CURRENT
    gimbal_yaw_motor.current_give = 0;
#endif

#if !GIMBAL_PITCH_MOTOR_HAVE_CURRENT
    gimbal_pitch_motor.current_give = 0;
#endif

    //mit格式:pos,kp,kd,vel,tor
    //pitch轴
    can_receive.mit_ctrl(0,0,0,0,gimbal_pitch_motor.current_give,gimbal_pitch_motor.id,gimbal_pitch_motor.ctrl.mode,gimbal_pitch_motor.tmp);
    //yaw轴
    can_receive.mit_ctrl(0,0,0,0,gimbal_yaw_motor.current_give,gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode,gimbal_yaw_motor.tmp);
    
} 



/*
 * @brief          手动设置云台编码器中值，最小最大机械相对角度
 * @param[in]      yaw_offse:yaw 中值
 * @param[in]      pitch_offset:pitch 中值
 * @param[in]      max_yaw:max_yaw:yaw 最大相对角度
 * @param[in]      min_yaw:yaw 最小相对角度
 * @param[in]      max_yaw:pitch 最大相对角度
 * @param[in]      min_yaw:pitch 最小相对角度
 * @retval         返回空
 * @waring         这个函数使用到gimbal_control 静态变量导致函数不适用以上通用指针复用
 */
void Gimbal::set_hand_operator_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch)
{
    gimbal_yaw_motor.offset_ecd = yaw_offset;
    gimbal_yaw_motor.max_encode_angle = max_yaw;
    gimbal_yaw_motor.min_encode_angle = min_yaw;

    gimbal_pitch_motor.offset_ecd = pitch_offset;
    gimbal_pitch_motor.max_encode_angle = max_pitch;
    gimbal_pitch_motor.min_encode_angle = min_pitch;
}


/**
 * @brief          云台在某些行为下，需要射击停止
 * @param[in]      none
 * @retval         1: no move 0:normal
 */

bool_t gimbal_cmd_to_shoot_stop(void)
{
    if (gimbal.gimbal_mode == GIMBAL_TO_MID || gimbal.gimbal_mode == GIMBAL_CALI || gimbal.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

