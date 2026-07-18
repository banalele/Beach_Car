#ifndef __PID_H
#define __PID_H
#include <stdint.h>
typedef struct pid_ctrl {
	float	target;
	float	measure;
	float 	err;
	float 	last_err;
	float	kp;
	float 	ki;
	float 	kd;
	float 	pout;
	float 	iout;
	float 	dout;
	float 	last_dout;
	float 	out;
	float	integral;
	float 	integral_max;
	float 	out_max;
	float		a;
} pid_ctrl_t;

typedef struct pid_watch {
	float	target1;

	float measure1;
	
	float	target2;

	float measure2;
	
	float out1;
	
	float out2;
	
	float	err1;

	float err2;
	
} pid_watch_t;

void single_pid_ctrl(pid_ctrl_t *pid);
float all_pid_calc(pid_ctrl_t *out,pid_ctrl_t *inn,float target,float mea_out,float mea_in,float inner_kp,uint8_t err_cal_mode);
void pid_err_cal(pid_ctrl_t *pid);
void pid_clear(pid_ctrl_t *pid);
void pid_watch(pid_ctrl_t *pid1, pid_ctrl_t *pid2, pid_watch_t * watch);

#endif
