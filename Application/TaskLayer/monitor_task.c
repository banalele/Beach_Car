/**
  ******************************************************************************
  * @file    monitor_task.c
  * @brief   监控任务
  *          1. 各模块心跳失联检测
  *          2. 监控遥控器状态，软件复位
  ******************************************************************************
  */
#include "monitor_task.h"
#include "device.h"
#include "motor.h"
#include "drv_uart.h"

/* 遥控器连续离线超过该时间(ms)，就重新武装一次 UART5 接收链 */
#define USART5_REINIT_OFFLINE_MS    (500u)

void StartMonitorTask(void const * argument)
{
	uint16_t usart5_offline_cnt = 0;

	for(;;)
	{
		rc_sensor.heart_beat(&rc_sensor);
		imu_sensor.heart_beat(&imu_sensor.work_state);
    rm_motor_list_heart_beat();

		/* UART5 接收链自愈：
		 * UART5 用的是"IDLE 中断 + 手工武装的 DBM DMA"，这条链一旦断掉
		 * (软复位时接收机仍在连续发帧、标志残留、错误中断把 DMAR/IDLEIE 清掉等)，
		 * 就会永久收不到数据，表现为遥控器一直离线、USART5_rxDataHandler 不再被调用。
		 * 这里只要检测到遥控器长时间离线就重新初始化一次，使其自动恢复。 */
		if (rc_sensor.work_state == DEV_OFFLINE)
		{
			if (usart5_offline_cnt < USART5_REINIT_OFFLINE_MS)
			{
				usart5_offline_cnt++;
			}
			else
			{
				usart5_offline_cnt = 0;
				USART5_Init();
			}
		}
		else
		{
			usart5_offline_cnt = 0;
		}
		
		osDelay(1);
	}
}

