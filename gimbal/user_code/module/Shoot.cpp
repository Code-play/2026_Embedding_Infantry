// #include "Shoot.h"

// #include "main.h"

// #include "bsp_fric.h"
// #include "user_lib.h"

// #ifdef __cplusplus //告诉编译器，这部分代码按C语言的格式进行编译，而不是C++的
// extern "C"
// {
// #include "bsp_laser.h"
// }
// #endif

// #include "detect_task.h"
// #include "bsp_buzzer.h"

// #include "Communicate.h"

// #define shoot_fric1_on(pwm) fric1_on((pwm)) //摩擦轮1pwm宏定义
// #define shoot_fric2_on(pwm) fric2_on((pwm)) //摩擦轮2pwm宏定义
// #define shoot_fric_off() fric_off()         //关闭两个摩擦轮

// #define shoot_laser_on() laser_on()   //激光开启宏定义
// #define shoot_laser_off() laser_off() //激光关闭宏定义
// //微动开关IO
// #define BUTTEN_TRIG_PIN HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)

// #define POWER_LIMIT         80.0f
// #define WARNING_POWER       40.0f
// #define WARNING_POWER_BUFF  50.0f

// #define NO_JUDGE_TOTAL_CURRENT_LIMIT 64000.0f // 16000 * 4,
// #define BUFFER_TOTAL_CURRENT_LIMIT   16000.0f
// #define POWER_TOTAL_CURRENT_LIMIT    20000.0f
// /*
// shoot射速上限 15 18 30 m/s
// shoot热量上限 50 100 150 280 400
// shoot热量冷却 10 20 30 40 60 80
// 一发shoot 10热量

// shoot射速上限 10 16 m/s
// shoot热量上限 100 200 300 350 500
// shoot热量冷却 20 40 60 80 100 120
// 一发shoot 100热量
// */
// fp32 fric_refree_para = 0.06f;//摩擦轮系数
// int lzy10=0;
// fp32 trigger_speed_to_radio = 0.7f;//拨盘系数

// //通过读取裁判数据,直接修改射速和射频等级
// //射速等级  摩擦电机
// fp32 shoot_fric_grade[4] = {0, 14.6 * fric_refree_para, 32 * fric_refree_para, 45 * fric_refree_para};

// //射频等级 拨弹电机
// fp32 shoot_trigger_grade[6] = {0, 8.666666f*trigger_speed_to_radio, 10.0f * trigger_speed_to_radio, 15.0f * trigger_speed_to_radio, 28.0f * trigger_speed_to_radio, 40.0f * trigger_speed_to_radio};

// //拨盘等级 摩擦轮等级
// uint8_t trigger_speed_grade=0;
// uint8_t fric_speed_grade;

// int fricflag=1;
// int is_shoot=1;
// int press_l=0;
// Shoot shoot;

// /**
//  * @brief          射击初始化，初始化PID，遥控器指针，电机指针
//  * @param[in]      void
//  * @retval         返回空
//  */
// void Shoot::init()
// {
//     shoot_rc = remote_control.get_remote_control_point();
//     last_shoot_rc = remote_control.get_last_remote_control_point();
//     //设置初试模式s
//     shoot_mode = SHOOT_STOP;

//     //摩擦轮电机
//         //获取电机数据
//         fric_motor_left.init(can_receive.get_shoot_motor_measure_point(LEFT_FRIC));
//         //初始化PID
//         fp32 fric_left_speed_pid_parm[5] = {FRIC_left_SPEED_PID_KP, FRIC_left_SPEED_PID_KI, FRIC_left_SPEED_PID_KD, FRIC_left_PID_MAX_IOUT, FRIC_left_PID_MAX_OUT};
//         fric_motor_left.speed_pid.init(PID_SPEED, fric_left_speed_pid_parm, &fric_motor_left.speed, &fric_motor_left.speed_set, NULL);
//         fric_motor_left.speed_pid.pid_clear();

//         //设置最大 最小值  左摩擦轮顺时针转 右摩擦轮逆时针转
//         fric_motor_left.max_speed = FRIC_MAX_SPEED;
//         fric_motor_left.min_speed = -FRIC_MAX_SPEED;
//         fric_motor_left.require_speed = -FRIC_MAX_REQUIRE_SPEED;

//         //获取电机数据
//         fric_motor_right.init(can_receive.get_shoot_motor_measure_point(RIGHT_FRIC));
//         //初始化PID
//         fp32 fric_right_speed_pid_parm[5] = {FRIC_right_SPEED_PID_KP, FRIC_right_SPEED_PID_KI, FRIC_right_SPEED_PID_KD, FRIC_right_PID_MAX_IOUT, FRIC_right_PID_MAX_OUT};
//         fric_motor_right.speed_pid.init(PID_SPEED, fric_right_speed_pid_parm, &fric_motor_right.speed, &fric_motor_right.speed_set, NULL);
//         fric_motor_right.speed_pid.pid_clear();

//         //设置最大 最小值  左摩擦轮顺时针转 右摩擦轮逆时针转
//         fric_motor_right.max_speed = FRIC_MAX_SPEED;
//         fric_motor_right.min_speed = -FRIC_MAX_SPEED;
//         fric_motor_right.require_speed = -FRIC_MAX_REQUIRE_SPEED;

//     trigger_motor.init(can_receive.get_shoot_motor_measure_point(TRIGGER));
//     //初始化PID
//     fp32 trigger_speed_pid_parm[5] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD, TRIGGER_READY_PID_MAX_IOUT, TRIGGER_READY_PID_MAX_OUT};
//     trigger_motor.speed_pid.init(PID_SPEED, trigger_speed_pid_parm, &trigger_motor.speed, &trigger_motor.speed_set, NULL);
//     trigger_motor.angle_pid.pid_clear();
//     // //TODO,此处限幅,暂时不设置
//     // //设置最大 最小值  左摩擦轮顺时针转 右摩擦轮逆时针转
//     // trigger_motor.max_speed = FRIC_MAX_SPEED_RMP;
//     // trigger_motor.min_speed = -FRIC_MAX_SPEED_RMP;
//     // trigger_motor.require_speed = -FRIC_REQUIRE_SPEED_RMP;

//     //摩擦轮 限位舵机状态
//     fric_status = FALSE;
//     limit_switch_status = FALSE;

//     // TODO 此处先添加,后面可能会删去
//     trigger_motor.angle = trigger_motor.motor_measure->ecd * MOTOR_ECD_TO_ANGLE;
//     trigger_motor.ecd_count = 0;
//     trigger_motor.current_give = 0;
//     trigger_motor.angle_set = trigger_motor.angle;
//     trigger_motor.speed = 0.0f;
//     trigger_motor.speed_set = 0.0f;


//     const static fp32 chassis_x_order_filter[1] = {SHOOT_ACCEL_FRIC_LEFT_NUM};
//     const static fp32 chassis_y_order_filter[1] = {SHOOT_ACCEL_FRIC_RIGHT_NUM};

//     shoot_cmd_slow_fric_left.init(SHOOT_CONTROL_TIME, chassis_x_order_filter);
//     shoot_cmd_slow_fric_right.init(SHOOT_CONTROL_TIME, chassis_y_order_filter);

//     //更新数据
//     feedback_update();

//     move_flag = 0;
//     cover_move_flag = 0;
//     key_time = 0;

//     //未防止卡弹, 上电后自动开启摩擦轮,可以手动关闭
//     // shoot_mode = SHOOT_READY_FRIC;
//     // buzzer_on(5, 10000);
// }

// /**
//  * @brief          射击状态机设置，遥控器下不射击，中间为摩擦轮开启状态，上为射击状态
//  * @param[in]      void
//  * @retval         void
//  */
// uint8_t temp_a;
// uint8_t temp_b;
// uint8_t temp_c;
// static uint16_t last_cover_key_value = 0;
// void Shoot::set_mode()
// {
//     static int8_t last_s = RC_SW_UP; //记录上一次遥控器按键值

//     if(switch_is_down(shoot_rc->rc.s[1]))
//     {
//         //buzzer_on(5,1000);
//         shoot_mode = SHOOT_STOP;
//     }
//     else if(switch_is_mid(shoot_rc->rc.s[1]))
//     {
//         shoot_mode = SHOOT_READY;
//     }

//     if(rc_s_time == RC_S_LONG_TIME||press_l_time > PRESS_L_LONG_TIME-350)
//     {
//         shoot_mode = SHOOT_CONTINUE_BULLET;
//     }
    
    


//     static uint16_t last_fric_key_value = 0;
//     //KEY_PRESSED_SHOOT_FRIC

//     //处于中档， 可以使用键盘开启/关闭摩擦轮
//     // if (if_key_singal_pessed(shoot_rc->key.v, last_shoot_rc->key.v,'G' ))
//     // {
//     //     fricflag=-fricflag;
//     // }

//     last_fric_key_value =shoot_rc->key.v;

    
//     if (switch_is_down(shoot_rc->rc.s[1]))
//     {
//         shoot_mode = SHOOT_STOP;
//     }

//     // //如果云台状态是 无力状态，就关闭射击
//      if (shoot_rc->rc.s[0]==0)
//      {
//          shoot_mode = SHOOT_STOP;
//      }
//     last_s = shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
// }

// /**
//  * @brief          射击数据更新
//  * @param[in]      void
//  * @retval         void
//  */
// void Shoot::feedback_update()
// {
//     shoot_last_key_v = shoot_rc->key.v;

//     //更新摩擦轮电机速度get_gimbal_motor_measure_point
//     fric_motor_left.speed = -fric_motor_left.motor_measure->speed_rpm * FRIC_RPM_TO_SPEED;
//     fric_motor_right.speed = fric_motor_right.motor_measure->speed_rpm * FRIC_RPM_TO_SPEED;

//     // 拨弹轮电机速度滤波一下
//     static fp32 trigger_speed_fliter_1 = 0.0f;
//     static fp32 trigger_speed_fliter_2 = 0.0f;
//     static fp32 trigger_speed_fliter_3 = 0.0f;

//     static const fp32 trigger_fliter_num[3] = {1.725709860247969f, -0.75594777109163436f, 0.030237910843665373f};
//     //二阶低通滤波
//     trigger_speed_fliter_1 = trigger_speed_fliter_2;
//     trigger_speed_fliter_2 = trigger_speed_fliter_3;
//     trigger_speed_fliter_3 = trigger_speed_fliter_2 * trigger_fliter_num[0] + trigger_speed_fliter_1 * trigger_fliter_num[1] + (trigger_motor.motor_measure->speed_rpm * MOTOR_RPM_TO_SPEED) * trigger_fliter_num[2];
//     trigger_motor.speed = trigger_speed_fliter_3;

//     if(can_receive.gimbal_receive.level<3){
//         trigger_speed_grade=2;
//     }
//     else if(can_receive.gimbal_receive.level<7){
//         trigger_speed_grade=3;
//     }
//     else{
//         trigger_speed_grade=4;
//     }



//     //电机圈数重置， 因为输出轴旋转一圈， 电机轴旋转 36圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
//     if (trigger_motor.motor_measure->ecd - trigger_motor.motor_measure->last_ecd > HALF_ECD_RANGE)
//     {
//         trigger_motor.ecd_count--;
//     }
//     else if (trigger_motor.motor_measure->ecd - trigger_motor.motor_measure->last_ecd < -HALF_ECD_RANGE)
//     {
//         trigger_motor.ecd_count++;
//     }

//     if (trigger_motor.ecd_count == FULL_COUNT)
//     {
//         trigger_motor.ecd_count = -(FULL_COUNT - 1);
//     }
//     else if (trigger_motor.ecd_count == -FULL_COUNT)
//     {
//         trigger_motor.ecd_count = FULL_COUNT - 1;
//     }
//     //计算拨盘电机输出轴角度
//     trigger_motor.angle = (trigger_motor.ecd_count * ECD_RANGE + trigger_motor.motor_measure->ecd) * MOTOR_ECD_TO_ANGLE;

//     // TODO 此处没有安装微动开关,暂时把key设置为0
//     //微动开关
//     key = 0;
//     //鼠标按键
//     last_press_l = press_l;
//     last_press_r = press_r;
//     press_l = shoot_rc->mouse.press_l;
//     press_r = shoot_rc->mouse.press_r;

//     //长按计时
//     if (press_l)
//     {
//         press_l_time++;
//     }
//     else
//     {
//         press_l_time = 0;
//     }
    
//     //射击开关下档时间计时
//     if (switch_is_up(shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL]))
//     {
//         if (rc_s_time < RC_S_LONG_TIME)
//         {
//             rc_s_time++;
//         }
//     }
//     else
//     {
//         rc_s_time = 0;
//     }

// }

// /**
//  * @brief          射击循环
//  * @param[in]      void
//  * @retval         返回can控制值
//  */
// void Shoot::set_control()
// {
//     //对摩擦轮电机输入控制值
//     fric_motor_left.speed_set = shoot_fric_grade[3];
//     fric_motor_right.speed_set = shoot_fric_grade[3];
//     if (shoot_mode == SHOOT_STOP)
//     {
//         fric_motor_left.speed_set = 0;
//         fric_motor_right.speed_set = 0;
      
//         trigger_motor.speed_set = 0.0f;
//     }
//     else if (shoot_mode == SHOOT_READY)
//     {
 
//         trigger_motor.speed_set = 0.0f;
 
//     }
//     else if (shoot_mode == SHOOT_CONTINUE_BULLET)
//     {
//         trigger_motor.speed_set = shoot_trigger_grade[1] * SHOOT_TRIGGER_DIRECTION;
//         cooling_ctrl();
//     }
// }

// /**
//  * @brief          发射机构弹速和热量控制
//  * @param[in]      void
//  * @retval
//  */
// void Shoot::cooling_ctrl()
// {
//     // shoot枪口热量上限, shoot枪口实时热量
//     uint16_t shoot_cooling_limit;
//     uint16_t shoot_cooling_heat;
//     shoot_cooling_limit = can_receive.gimbal_receive.shooter_barrel_heat_limit ;
//     shoot_cooling_heat = can_receive.gimbal_receive.shooter_17mm_1_barrel_heat;
//     if(shoot_cooling_limit-shoot_cooling_heat<=30)
//     {
//         trigger_motor.speed_set = 0;
//     }
// }

// /**
//  * @brief          PID计算
//  * @param[in]      void
//  * @retval
//  */
// void Shoot::solve()
// {
//     if (shoot_mode == SHOOT_STOP)
//     {
//         shoot_laser_off();
//         fric_status = FALSE;
//         trigger_motor.speed_set = 0;
//         fric_motor_left.speed_set = 0;
//         fric_motor_right.speed_set = 0;
//     }
//     else
//     {
//         if (shoot_mode < SHOOT_CONTINUE_BULLET)
//         {
//             trigger_motor.speed_set = 0;
//         }
//     }
    
//     if (fric_motor_left.speed_set > fric_motor_left.max_speed)
//         fric_motor_left.speed_set = fric_motor_left.max_speed;
//     else if (fric_motor_left.speed_set < fric_motor_left.min_speed)
//         fric_motor_left.speed_set = fric_motor_left.min_speed;

//     if (fric_motor_right.speed_set > fric_motor_right.max_speed)
//         fric_motor_right.speed_set = fric_motor_right.max_speed;
//     else if (fric_motor_right.speed_set < fric_motor_right.min_speed)
//         fric_motor_right.speed_set = fric_motor_right.min_speed;

//     fric_motor_left.current_set = -fric_motor_left.speed_pid.pid_calc();
//     fric_motor_right.current_set = fric_motor_right.speed_pid.pid_calc();
//     trigger_motor.current_set = trigger_motor.speed_pid.pid_calc();


// }

// void Shoot::output()
// {
//     fric_motor_left.current_give = (int16_t)(fric_motor_left.current_set);
//     fric_motor_right.current_give = (int16_t)(fric_motor_right.current_set);
//     trigger_motor.current_give = trigger_motor.current_set;


//     //发送电流
//     can_receive.can_cmd_shoot_motor(fric_motor_left.current_give, fric_motor_right.current_give, trigger_motor.current_give, 0);
//     //can_receive.can_cmd_shoot_motor(1000, 0, trigger_motor.current_give, 0);

// }



// int cover_time =0;





// /**
//  * @brief          摩擦轮刚打开时,云台抬头
//  * @param[in]      none
//  * @retval         1: no move 0:normal
//  */
// bool_t shoot_open_fric_cmd_to_gimbal_up()
// {
//     if (shoot.shoot_mode > SHOOT_READY_FRIC)
//     {
//         return 1;
//     }
//     else
//     {
//         return 1;
//     }
// }

// // float fabs(float x)
// // {
// //     return (x < 0) ? -x : x;
// // }

// // int16_t abs_int16(int16_t x)
// // {
// //     return (x < 0) ? -x : x;
// // }

// // fp32 abs_fp32(fp32 x){
// //     return (x < 0) ? -x : x;
// // }

// // fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue)
// // {
// //     if (maxValue < minValue)
// //     {
// //         return Input;
// //     }

// //     if (Input > maxValue)
// //     {
// //         fp32 len = maxValue - minValue;
// //         while (Input > maxValue)
// //         {
// //             Input -= len;
// //         }
// //     }
// //     else if (Input < minValue)
// //     {
// //         fp32 len = maxValue - minValue;
// //         while (Input < minValue)
// //         {
// //             Input += len;
// //         }
// //     }
// //     return Input;
// // }