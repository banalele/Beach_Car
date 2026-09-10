/**
  ******************************************************************************
  * @file    control_task.c
  * @brief   ��������,����������̨�ͷ������
  ******************************************************************************
  */
#include "control_task.h"
#include "motor.h"
void StartCtrlTask(void const * argument)
{

	for(;;)
	{
    imu_sensor.update(&imu_sensor);
    Motor_Group.group_set_torque(&Motor_Group);
		osDelay(1);
	}
}
