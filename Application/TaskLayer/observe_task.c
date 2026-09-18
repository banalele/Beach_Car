/**
  ******************************************************************************
  * @file    observe_task.c
  * @brief   状态量观测任务
  *          1. 更新底盘各种状态变量（优先级最低）
  ******************************************************************************
  */
#include "observe_task.h"
#include "imu_sensor.h"
#include "motor.h"

void StartUpdataTask(void const * argument)
{
	for(;;)
	{
		
		
		 osDelay(1);
	}
}
