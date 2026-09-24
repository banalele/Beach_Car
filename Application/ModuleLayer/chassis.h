#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include "PID.h"
#include "stdbool.h"
typedef enum
{
    C_SLEEP,
	C_INT,
	C_MEC,
    C_IMU,
}Chassis_Mode_e;

typedef struct Chassis_Target_struct_t
{
	float speed;//目标速度
	float speed_max;
	float cycle_speed;
	float cycle_max;
	float yaw_angle;

	float screen_speed;
	float bucket_speed;
	float bucket_off;
	float bucket_on;
	float bucket_lenth;
	float bucket_find_current;
	float block_time;
	float block_time_max;
}Chassis_Target_t;

typedef struct Chassis_Rc_Input_struct_t {
    int16_t ch3_now; // 前后
    int16_t ch3_last;
    int16_t ch2_now; // 腿长
    int16_t ch2_last;
    int16_t ch1_now; // 腿长
    int16_t ch1_last;
    int16_t ch0_now; // 偏航
    int16_t ch0_last;

} Chassis_Rc_Input_t;

typedef struct
{
	pid_ctrl_t angle;
	pid_ctrl_t speed;
	
}Chassis_Imu_Pid_t;

/*底盘结构体*/
typedef struct Chassis_struct_t
{

	Chassis_Mode_e mode;

	Chassis_Mode_e last_mode;

	bool bucket_init;

	Chassis_Target_t* target;
	
	Chassis_Rc_Input_t* rc_input;
	
	Chassis_Imu_Pid_t *follow_gimbal_pid;

	void (*init)(struct Chassis_struct_t* My_Chassis);//初始化函数
	
	void (*heartbeat)(struct Chassis_struct_t* My_Chassis);
	
	void (*work)(struct Chassis_struct_t* My_Chassis);
	
}Chassis_t;

extern Chassis_t Chassis;
#endif // __CHASSIS_H__
