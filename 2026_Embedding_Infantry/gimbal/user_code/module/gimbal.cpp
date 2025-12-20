#include "gimbal.h"

//调试参数
uint16_t aa=0 ;
//自瞄相关数据
bool_t auto_switch = 0; //自瞄开关

//云台模块 对象
Gimbal gimbal;

// Yaw0 Pitch1
//       p     i     D     F     IOUT     OUT
float Gimbal_SPEED_PID[2][6] = {{1000.0f,0.0f,40.0f,0.0f,1.0f,2000.0f},{8000.0f,0.0f,0.0f,0.0f,10.0f,20000.0f}};

float Gimbal_ENCODE_PID[2][6] = {{8.0f,0.0f,0.0f,0.0f,1.0f,12.0f},{30.0f,0.01f,3.0f,0.0f,1.0f,100.0f}};

float Gimbal_GYRO_PID[6] ={8.0f,0.0f,0.0f,0.0f,1.0f,12.0f};


/**
 * @brief          初始化云台
 * @Author         WSJ
 */
void Gimbal::init()
{
    /*---------------------------遥控器---------------------------------*/
    //遥控器数据指针获取
    gimbal_RC = vt13.get_vt13_remote_control_point();
    last_gimbal_RC = vt13.get_last_vt13_remote_control_point();

    /*----------------------------电机-----------------------------------*/
    gimbal_yaw_motor=DM_Motor(CAN_YAW_MOTOR_ID,MASTER_YAW_MOTOR_ID, can_receive.get_dm_motor_measure_point(0));
    gimbal_yaw_motor.dm_mit_init();
    gimbal_yaw_motor.speed_pid.init(PID_SPEED, Gimbal_SPEED_PID[0], &gimbal_yaw_motor.speed, &gimbal_yaw_motor.speed_set, NULL);
    gimbal_yaw_motor.encode_angle_pid.init(PID_ANGLE, Gimbal_ENCODE_PID[0], &gimbal_yaw_motor.encode_angle, &gimbal_yaw_motor.encode_angle_set, NULL);
    gimbal_yaw_motor.gyro_angle_pid.init(PID_ANGLE, Gimbal_GYRO_PID, &gimbal_yaw_motor.gyro_angle, &gimbal_yaw_motor.gyro_angle_set, NULL);

    gimbal_pitch_motor=DM_Motor(CAN_PITCH_MOTOR_ID,MASTER_PITCH_MOTOR_ID,can_receive.get_dm_motor_measure_point(1));
    gimbal_pitch_motor.dm_mit_init();
    gimbal_pitch_motor.speed_pid.init(PID_SPEED, Gimbal_SPEED_PID[1], &gimbal_pitch_motor.speed, &gimbal_pitch_motor.speed_set,NULL);
    gimbal_pitch_motor.encode_angle_pid.init(PID_ANGLE, Gimbal_ENCODE_PID[1], &gimbal_pitch_motor.encode_angle, &gimbal_pitch_motor.encode_angle_set, NULL);

    /*------------------------云台状态机初始化----------------------------*/
    //初始化初始状态为无力模式
    gimbal_mode = GIMBAL_ZERO_FORCE;
    last_gimbal_mode = gimbal_mode;

    /*--------------------------滤波值初始化-----------------------------*/
    // const static fp32 gimbal_yaw_high_pass_filter_para[1] = {GIMBAL_ACCEL_YAW_NUM};
    // const static fp32 gimbal_pitch_high_pass_filter_para[1] = {GIMBAL_ACCEL_PITCH_NUM};
    //一阶高通滤波初始化
    //gimbal_yaw_high_pass_filter.init(GIMBAL_CONTROL_TIME, gimbal_yaw_high_pass_filter_para);
    //gimbal_pitch_high_pass_filter.init(GIMBAL_CONTROL_TIME, gimbal_pitch_high_pass_filter_para);

    feedback_update();
}


void Gimbal::feedback_update()
{
    //按键数据更新
    // key_state_update();
    //模式切换数据保存
    mode_change_save();
    last_gimbal_mode = gimbal_mode;
    gimbal_data_update();
}

void Gimbal::mode_change_save()
{
    //切入底盘跟随云台模式
    if (last_gimbal_mode != GIMBAL_TOP && gimbal_mode == GIMBAL_TOP)
    {
        gimbal_yaw_motor.gyro_angle_set = gimbal_yaw_motor.gyro_angle;
        gimbal_yaw_motor.encode_angle_set = gimbal_yaw_motor.encode_angle;
        gimbal_pitch_motor.encode_angle_set = gimbal_pitch_motor.encode_angle;
    }
    //切入自由控制模式
    else if (last_gimbal_mode != GIMBAL_FREE && gimbal_mode == GIMBAL_FREE)
    {
        gimbal_yaw_motor.encode_angle_set = gimbal_yaw_motor.encode_angle;
        gimbal_pitch_motor.encode_angle_set = gimbal_pitch_motor.encode_angle;
    }

}
/**
 * @brief          云台数据计算更新
 * @Author         WSJ
 */
void Gimbal::gimbal_data_update()
{
    gimbal_pitch_motor.update();
    gimbal_yaw_motor.update();
    gimbal_yaw_motor.encode_angle = uint_to_float(gimbal_yaw_motor.motor_measure->p_int, -gimbal_yaw_motor.tmp.pmax, gimbal_yaw_motor.tmp.pmax, 16);//gimbal_pitch_motor.motor_measure->p_int
    gimbal_yaw_motor.speed = uint_to_float(gimbal_yaw_motor.motor_measure->v_int, -gimbal_yaw_motor.tmp.vmax, gimbal_yaw_motor.tmp.vmax, 12);

}


void Gimbal::key_state_update()
{
    /*--------------------------按键状态更新------------------------------*/
    //获取上一次的按键状态
    // gimbal_last_key_v = gimbal_RC->key.v;
    // last_press_r = press_r;
    // press_r = gimbal_RC->mouse.press_r;
    // press_l = gimbal_RC->mouse.press_l;
    // is_shoot=false;
    // //鼠标右键长按计时
    // if (press_r)
    // {
    //     if (press_r_time < PRESS_R_LONG_TIME)
    //     {
    //         press_r_time++;
    //     }
    // }
    // else
    // {
    //     press_r_time = 0;
    // }

    // //鼠标左键长按计时
    // if (press_l)
    // {
    //     press_l_time++;
    // }
    // else
    // {
    //     press_l_time = 0;
    // }
    // if(press_l_time>50){
    //     is_shoot=true;
    // }

    // press_stop = if_key_pessed(gimbal_RC->key.v, KEY_PRESSED_STOP_GIMBAL);

    // //长按自锁按键长按计时
    // if (press_stop)
    // {
    //     if (press_stop_time < PRESS_STOP_LONG_TIME)
    //     {
    //         press_stop_time++;
    //     }
    // }
    // else
    // {
    //     press_stop_time = 0;
    // }

    // if (press_stop && gimbal_stop_flag == true) //单击自锁按键并且开启完毕
    // {
    //     gimbal_stop_flag = false;
    // }
    // if (press_stop_time == PRESS_STOP_LONG_TIME && gimbal_stop_flag == false) //长按自锁按键并且关闭完毕
    // {
    //     gimbal_stop_flag = true;
    // }

    // if (gimbal_RC->rc.ch[4] > 500)
    // {
    //     gimbal_stop_flag = true;
    // }
    // else
    // {
    //     gimbal_stop_flag = false;
    // }
    // //更新按键状态
    // last_gimbal_RC->key.v = gimbal_RC->key.v;
}





void Gimbal::set_mode()
{
    //记录上一次的模式
    last_gimbal_mode = gimbal_mode;

    //拨杆改变模式(在这里修改拨杆值对应的模式)
    switch_control();

}



void Gimbal::switch_control()
{
    if (switch_is_up(gimbal_RC->rc.mode_sw))
    {
        gimbal_mode = GIMBAL_TOP;
    }
    else if (switch_is_mid(gimbal_RC->rc.mode_sw))
    {
        gimbal_mode = GIMBAL_FREE;
    }
    else if (switch_is_down(gimbal_RC->rc.mode_sw))
    {
        gimbal_mode = GIMBAL_ZERO_FORCE;
    }
}


void Gimbal::set_control()
{
    
    fp32 add_yaw_angle = 0.0f;
    fp32 add_pitch_angle = 0.0f;

    if (gimbal_mode == GIMBAL_TOP)
    {

        
        gimbal_top_control(&add_yaw_angle, &add_pitch_angle);
        gimbal_yaw_motor.angle_limit(add_yaw_angle, GYRO_ANGLE, YAW);
        gimbal_pitch_motor.angle_limit(add_pitch_angle, ENCODE_ANGLE, PITCH);

      
    }
    else if (gimbal_mode == GIMBAL_FREE)
    {

        gimbal_free_control(&add_yaw_angle, &add_pitch_angle);//遥控器决定云台怎么动
        
    }
}

#define rc_deadband_limit(input, output, dealine) {      \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                 \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }


void Gimbal::gimbal_top_control(fp32 *yaw, fp32 *pitch)
{   
    bool gimbal_stop_flag = 1;

        if (yaw == NULL || pitch == NULL)
    {
        return;
    }

//     //长按右键 打开自瞄 松开关闭自瞄
//     if (press_r_time == PRESS_R_LONG_TIME && auto_switch == FALSE)
//     {

//         auto_switch = TRUE;
//     }
//     else if (press_r_time != PRESS_R_LONG_TIME && auto_switch == TRUE)
//     {

//         auto_switch = FALSE;
//     }
// #if GIMABL_VISION_DEBUG
// 		    update_auto_pid();
//         auto_switch = TRUE;
// #endif
//     //当在自瞄模式下且识别到目标,云台控制权交给mini pc
//     if ( vision_if_find_target() == TRUE&&auto_switch==true)
//     {
//         vision_error_angle(&(gimbal_yaw_motor.gyro_angle_set), pitch); //获取yaw 和 pitch的偏移量
        
//         *yaw=0;
//     }
    if(gimbal_stop_flag)
    {
        static int16_t yaw_channel = 0, pitch_channel = 0;//只定义一次
        //死区限制
        rc_deadband_limit(gimbal_RC->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
        rc_deadband_limit(gimbal_RC->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

        *yaw = yaw_channel * YAW_RC_SEN + gimbal_RC->mouse.x * YAW_MOUSE_SEN;
        *pitch = pitch_channel * PITCH_RC_SEN + gimbal_RC->mouse.y * PITCH_MOUSE_SEN;

        //掉头控制
        //turn_around_control(yaw);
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




// void Gimbal::gimbal_top_control()
// {
//     if (yaw == NULL || pitch == NULL)
//     {
//         return;
//     }

//     //当在自瞄模式下且识别到目标,云台控制权交给mini pc
//     if ( vision_if_find_target() == TRUE&&auto_switch==true)
//     {
//         vision_error_angle(&(gimbal_yaw_motor.gyro_angle_set), pitch); //获取yaw 和 pitch的偏移量
//         *yaw=0;
//     }
//     else
//     {
//         fp32 yaw_channel = 0, pitch_channel = 0;
//         //死区限制
//         rc_deadband_limit(gimbal_RC->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
//         rc_deadband_limit(gimbal_RC->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
  
//         *yaw = yaw_channel * YAW_RC_SEN + gimbal_RC->mouse.x * YAW_MOUSE_SEN;
//         *pitch = pitch_channel * PITCH_RC_SEN + gimbal_RC->mouse.y * PITCH_MOUSE_SEN;

//     }
    
//     gimbal_pitch_motor.set(fp32_constrain(gimbal_pitch_motor.encode_angle_set+*pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE) , ENCODE_ANGLE);
//     gimbal_yaw_motor.set(rad_format(gimbal_yaw_motor.encode_angle_set+*yaw) , GYRO_ANGLE);

// }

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
    fp32 yaw_channel = 0, pitch_channel = 0;
    
    rc_deadband_limit(gimbal_RC->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    rc_deadband_limit(gimbal_RC->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

    *yaw =  yaw_channel * YAW_RC_SEN + gimbal_RC->mouse.x * YAW_MOUSE_SEN;
    *pitch = pitch_channel * PITCH_RC_SEN + gimbal_RC->mouse.y * PITCH_MOUSE_SEN;

    gimbal_pitch_motor.set(fp32_constrain(gimbal_pitch_motor.encode_angle_set+*pitch, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE) , ENCODE_ANGLE);
    gimbal_yaw_motor.set(rad_format(gimbal_yaw_motor.encode_angle_set+*yaw) , ENCODE_ANGLE);
}

/**
 * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @retval         none
 */
// void Gimbal::gimbal_motionless_control(fp32 *yaw, fp32 *pitch)
// {
//     if (yaw == NULL || pitch == NULL)
//     {
//         return;
//     }
//     *yaw = 0.0f;
//     *pitch = 0.0f;
// }


void Gimbal::solve()
{
		
	
    if (gimbal_mode == GIMBAL_TOP)
    {
        gimbal_yaw_motor.solve(GYRO_ANGLE);
        gimbal_pitch_motor.solve(ENCODE_ANGLE);
    }
    else if (gimbal_mode == GIMBAL_FREE)
    {
         gimbal_yaw_motor.solve(ENCODE_ANGLE);
        //gimbal_pitch_motor.solve(ENCODE_ANGLE);
    }

}


void Gimbal::output()
{
     gimbal_yaw_motor.current_give = 0.001f*gimbal_yaw_motor.current_give;
	
    if (gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        gimbal_yaw_motor.current_give = 0;
        gimbal_pitch_motor.current_give = 0;
        can_receive.DISABLE_DM_Motor_mode(gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode);
        can_receive.DISABLE_DM_Motor_mode(gimbal_pitch_motor.id,gimbal_yaw_motor.ctrl.mode);
    }
    else{
        while(gimbal_pitch_motor.motor_measure->state==0){
            can_receive.ENABLE_DM_Motor_mode(gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode);
            can_receive.ENABLE_DM_Motor_mode(gimbal_pitch_motor.id,gimbal_yaw_motor.ctrl.mode);
						
            
        }
    }


    //mit格式:pos,kp,kd,vel,tor
    //pitch轴
    //can_receive.mit_ctrl(0,0,0,0,gimbal_pitch_motor.current_give,gimbal_pitch_motor.id,gimbal_pitch_motor.ctrl.mode,gimbal_pitch_motor.tmp);
    can_receive.mit_ctrl(gimbal_pitch_motor.encode_angle_set,30,1.2,0,0,gimbal_pitch_motor.id,gimbal_pitch_motor.ctrl.mode,gimbal_pitch_motor.tmp);
    //yaw轴
    can_receive.mit_ctrl(0,0,0,0,gimbal_yaw_motor.current_give,gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode,gimbal_yaw_motor.tmp);
    //can_receive.mit_ctrl(gimbal_yaw_motor.encode_angle_set,30,1.2,0,0,gimbal_yaw_motor.id,gimbal_yaw_motor.ctrl.mode,gimbal_yaw_motor.tmp);
    //yaw轴
} 



int Gimbal::float_to_uint(fp32 x_float, fp32 x_min, fp32 x_max, int bits)
{
	fp32 span = x_max - x_min;
	fp32 offset = x_min;
	return (int) ((x_float-offset)*((fp32)((1<<bits)-1))/span);
}


fp32 Gimbal::uint_to_float(int x_int, fp32 x_min, fp32 x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	fp32 span = x_max - x_min;
	fp32 offset = x_min;
	return ((fp32)x_int)*span/((fp32)((1<<bits)-1)) + offset;
}

