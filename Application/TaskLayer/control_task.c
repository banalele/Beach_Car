/**
  ******************************************************************************
  * @file    control_task.c
  * @brief   ��������,����������̨�ͷ������
  ******************************************************************************
  */
#include "control_task.h"
#include "motor.h"
#include "car.h"

void StartCtrlTask(void const * argument)
{

for(;;)
{
    imu_sensor.update(&imu_sensor);
    Car_Work();
	if (rc_sensor.work_state == DEV_ONLINE) // 开控云台复位
	{
		Motor_Group.group_set_torque(&Motor_Group);
	}
	else
	{
		Car.mode = Sleep_Mode;
		Motor_Group.group_sleep(&Motor_Group);
		Motor_Group.group_set_torque(&Motor_Group);
	}
    
	osDelay(1);
}
}
