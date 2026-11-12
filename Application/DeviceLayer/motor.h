#ifndef __MOTOR_H
#define __MOTOR_H

#include "rp_config.h"
#include "can_protocol.h"
#include "rm_motor.h"
#include "drv_can.h"


typedef enum{
	WHEEL_L= 0,
	WHEEL_R,
	SCREEN_L,
  	SCREEN_R, 
	BUCKET,
	MOTOR_CNT,
}Motor_List_e;


#define   ID_WHEEL_L    0x201
#define   ID_WHEEL_R    0x202
#define   ID_SCREEN_L     0x203
#define   ID_SCREEN_R     0x204
#define   ID_BUCKET     0x205

extern Motor_RM_t Motor[MOTOR_CNT];
extern Motor_RM_Group_t Motor_Group;

/* Exported functions --------------------------------------------------------*/
void rm_motor_list_init(void);
void rm_motor_list_heart_beat(void);
void kt_motor_list_init(void);
void ht_motor_list_init(void);
void dm_motor_list_init(void);
uint8_t rm_motor_list_workstate(void);

#endif

