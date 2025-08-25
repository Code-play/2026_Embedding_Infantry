#include "communicate_task.h"

#include "Communicate.h"


int a=0;

/**
* @brief          communucat_task
* @param[in]      pvParameters: NULL
* @retval         none
*/






void communicate_task(void const * pvParameters)
{
  vTaskDelay(COMMUNICATE_TASK_INIT_TIME);

  //communicate.init();

  while (1)
  {
    
    a++;
    //communicate.run();

    //系统延时
    vTaskDelay(COMMUNICATE_CONTROL_TIME_MS);
  }
}






