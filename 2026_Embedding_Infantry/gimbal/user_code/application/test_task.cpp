#include "test_task.h"
#include "Can_receive.h"
#include "Motor.h"
#include "Communicate.h"


int a=0;

/**
* @brief          communucat_task
* @param[in]      pvParameters: NULL
* @retval         none
*/

int p_min=0xFFFF;
int p_max = 0;

//ak电机测试代码，注意：使能失能零点指令是can扩展帧，MIT控制指令是can普通帧
//电机不转解决方案：断电机的电，再上电重启程序
void test_task(void const * pvParameters)
{
    // vTaskDelay(TEST_TASK_INIT_TIME);

    // BSP_Buzzer_Init();

    // while (1){
    //     a++;
    //     //LED灯
    //     //WS2812_Ctrl(a%255, (a*2)%255, (a*3)%255);
    //     //蜂鸣器
    //     //BSP_Buzzer_On();

    //     vTaskDelay(TEST_CONTROL_TIME_MS);
    // }
    vTaskDelay(100);

    esc_inf_t ak10_9;
    ak10_9.pmax = AK10_9_KV50_P_MAX;
    ak10_9.vmax = AK10_9_KV50_V_MAX;
    ak10_9.tmax = AK10_9_KV50_T_MAX;
		can_receive.SET_AK_Motor_Zero(&AKMOTOR_CAN, CAN_AK_MOTOR_ID);
    can_receive.ENABLE_AK_Motor_mode(&AKMOTOR_CAN, CAN_AK_MOTOR_ID);

    vTaskDelay(10);

    int cnt=5000;
    while(cnt--)
    {
		//速度控制
			//can_receive.ak_mit_ctrl
      //(
      //&AKMOTOR_CAN,
      //0.0f,//位置
      //0.0f,//p
      //1.0f,//d
      //3.14f,//速度-
      //0.0f,//扭矩
      //CAN_AK_MOTOR_ID,
      //ak10_9);
		//角度控制
      can_receive.ak_mit_ctrl
      (
      &AKMOTOR_CAN,
      6.28f,//位置
      0.5f,//p
      0.4f,//d
      0.0f,//速度
      0.0f,//扭矩
      CAN_AK_MOTOR_ID,
      ak10_9);
		//扭矩控制
    //  can_receive.ak_mit_ctrl
    //  (
    //  &AKMOTOR_CAN,
    //  0.0f,//位置
    //  0.0f,//p
    //  0.0f,//d
    //  0.0f,//速度
    //  0.75f,//扭矩
    //   CAN_AK_MOTOR_ID,
    //   ak10_9);
      //serialplot.send_yaw_sysid_frame();
			vTaskDelay(1);
    } 
	can_receive.DISABLE_AK_Motor_mode(&AKMOTOR_CAN, CAN_AK_MOTOR_ID);
}






