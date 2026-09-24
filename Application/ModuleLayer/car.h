#ifndef __CAR_H__
#define __CAR_H__
#include "device.h"
#include "rp_config.h"
#include "chassis.h"

#define WHEEL_UP_TO_ONCE  rc_sensor.info->thumbwheel.step[0] != last_thumbwheel_step[0]
#define WHEEL_DOWN_TO_ONCE rc_sensor.info->thumbwheel.step[2] != last_thumbwheel_step[2] 

typedef enum
{
    RC_CTRL = 0,
    KEY_CTRL,
    VISION_CTRL,

} Car_Ctrl_e;

typedef enum
{
	Sleep_Mode = 0,
	Init_Mode,
	Imu_Mode,
	Mec_Mode,
	
}Car_Mode_e;

typedef struct
{
	bool screen;
	bool bucket;
}Car_Flag_t;

typedef struct Car_struct_t
{
	
	Car_Ctrl_e ctrl;
	
	Car_Mode_e mode;

    uint32_t init_cnt;
    uint32_t init_max;

	Car_Flag_t flag;
}Car_t;

extern Car_t Car;
void RC_Status_Update(void);
void Car_Init(void);
void Car_Work(void);

#endif // __CAR_H__
