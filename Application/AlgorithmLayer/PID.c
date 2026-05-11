#include "pid.h"
#include "rp_math.h"

void single_pid_ctrl(pid_ctrl_t *pid)
{
    // ?????(???????????)
	//pid->err = pid->target-pid->measure;
    pid->integral += pid->err;

    pid->integral = constrain(pid->integral, -pid->integral_max, pid->integral_max);\
     // p i d ?????
    pid->pout = pid->kp * pid->err;
    pid->iout = pid->ki * pid->integral;
	//????????
    pid->dout = Lowpass(pid->last_dout,pid->kd * (pid->err - pid->last_err),0.7);
	pid->last_dout=pid->dout;
    // ??pid???
    pid->out = pid->pout + pid->iout + pid->dout;
    pid->out = constrain(pid->out, -pid->out_max, pid->out_max);
    // ???????
    pid->last_err = pid->err;
    
}

/**
 *	@brief	pid??? ????? ??  ???????? ????? ?????  ?????kp?????? err????
 *          err_cal_mode?err???? ????????? 0?1?2 ?????0 yaw???1 
						?????? 3
 *         ?????NULL
 *	@note   ?????
			pid_ctrl_t *out	  = ;
			pid_ctrl_t *inn	  = ;
			float target   	  = ;
			float mea_out       = ;
			float mea_in        = ;
			float inner_kp      = ;
			uint8_t err_cal_mode= ;
			=all_pid_calc (out,inn,target,mea_out,mea_in,inner_kp,err_cal_mode);
 *  @author HERMIT_PURPLE
 *
 *  @return ??????
 */

float  all_pid_calc (pid_ctrl_t *out,pid_ctrl_t *inn,float target,float mea_out,float mea_in,float inner_kp,uint8_t err_cal_mode)
{
	if(inn == NULL)return 0;  //??????0
	
	 else if(out == NULL&&inn!=NULL)  //?????
	{
		inn->target=target;
		inn->measure=mea_in;
		inn->err=inn->target-mea_in;
		single_pid_ctrl(inn);
		return inn->out;
	}
	
	else if(out != NULL&&inn!=NULL)  //??PID
	{
		
		out->target=target;
		out->measure=mea_out;
		out->err=out->target-out->measure; //?????????????????
		switch(err_cal_mode)
		{
			
			case 0:			
				break;
			
			case 1:
				out->err = motor_half_cycle(out->err, 8191);
				break;		
			
			case 2:
				out->err = motor_half_cycle(out->err, 8191);
				out->err = motor_half_cycle(out->err, 4095);
				break;
			
			case 3:
				out->err = motor_half_cycle(out->err, 360);
				break;
			
			case 4:
				out->err = motor_half_cycle(out->err, 65535);
				break;
			
			default:
				break;
		}
		
		single_pid_ctrl(out);  //??????????????
		inn->target=out->out; //?????????????
		inn->measure=mea_in*inner_kp;//????kp??????????
		inn->err=inn->target+inn->measure;  //???????
		single_pid_ctrl(inn);
		return inn->out;  //???????
	}
	else  //?????
	{
		return 0;
	}
}

void pid_err_cal(pid_ctrl_t *pid)
{
	pid->err = pid->target - pid->measure;
}

/*????????????????*/
void pid_clear(pid_ctrl_t *pid)
{
	pid->integral = 0;
}

//pid?????????
void pid_watch(pid_ctrl_t *pid1, pid_ctrl_t *pid2, pid_watch_t * watch)
{
	watch->measure1 = pid1->measure;
	watch->target1 = pid1->target;
	watch->measure2 = pid2->measure;
	watch->target2 = pid2->target;
	watch->out1 = pid1->out;
	watch->out2 = pid2->out;
	watch->err1 = pid1->err;
	watch->err2 = pid2->err;
}
