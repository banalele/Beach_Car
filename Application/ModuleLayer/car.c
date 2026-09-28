#include "car.h"


Car_t Car = {
    .ctrl = RC_CTRL,

	.mode = Sleep_Mode,

	.init_cnt = 0,
	.init_max = 2000,
	.flag.bucket = false,
	.flag.screen = false,
};
uint16_t last_thumbwheel_step[4] ={0};
void RC_Status_Update(void)
{
	if (rc_sensor.work_state == DEV_OFFLINE)
	{
		Car.mode = Sleep_Mode;
		Car.flag.bucket = false;
		Car.flag.screen = false;
	}else
	{
		if(rc_sensor.info->s1 == RC_SW_UP && rc_sensor.info->s2 == RC_SW_DOWN)                
		{
			Car.ctrl = VISION_CTRL;
		}
		else
		{
			Car.ctrl = RC_CTRL;
		}
		
		switch(Car.mode)
		{
			case Sleep_Mode:
				Car.mode = Init_Mode;
				Car.init_cnt = 0;
				break;

			case Init_Mode:
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
				Car.mode = Mec_Mode;

			break;
			case Imu_Mode:
			if(WHEEL_UP_TO_ONCE)
			{
				Car.mode = Mec_Mode;
				
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
			
			}
				
			break;

			case Mec_Mode:
			if(WHEEL_UP_TO_ONCE)
			{
				Car.mode = Imu_Mode;
				
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
				
			}
		}

		if(rc_sensor.info->s1 == RC_SW_MID && rc_sensor.info->s2 == RC_SW_UP) 
		{
			if(WHEEL_DOWN_TO_ONCE)
			{
				Car.flag.screen = !Car.flag.screen;
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
			}
		}
		if(rc_sensor.info->s1 == RC_SW_DOWN && rc_sensor.info->s2 == RC_SW_UP) 
		{
			if(WHEEL_DOWN_TO_ONCE)
			{
				Car.flag.bucket = !Car.flag.bucket;
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
			}
		}
		if(rc_sensor.info->s1 == RC_SW_DOWN && rc_sensor.info->s2 == RC_SW_DOWN) 
		{
			if(WHEEL_DOWN_TO_ONCE)
			{
				for (int i = 0; i < 4;i++)
				{
					last_thumbwheel_step[i] = rc_sensor.info->thumbwheel.step[i];
				}
				HAL_NVIC_SystemReset();
			}
		}
	}
	
	
}


void Car_Init(void)
{
    Chassis.init(&Chassis);
}

void Car_Work(void)
{
    
    RC_Status_Update();
    Chassis.work(&Chassis);
}



