#include "chassis.h"
#include "rc_sensor.h"
#include "config_chassis.h"
#include "rp_math.h"
#include "car.h"
#include "motor.h"

static void Chassis_Init(Chassis_t* p_chassis);
void Chassis_Work(Chassis_t* p_chassis);
void Chassis_Mode_Update(void);

static void Chassis_Rc_Input(Chassis_Rc_Input_t *rc_input);
static void Chassis_Target_Update(Chassis_t* p_chassis);
//扭矩计算
void Chassis_Torque_Cal(Chassis_t *p_chassis);
static void block_check(Chassis_t* p_chassis);

Chassis_Rc_Input_t Chassis_Rc = {0};

Chassis_Target_t My_Chassis_Target = 
{
	.speed = 0.f,
	.speed_max = 40.f,
	.cycle_speed = 0.f,
	.cycle_max = 30.f,
	.screen_speed = 5.f,
	.bucket_speed = 2.f,
	.bucket_on = 0,
	.bucket_off = 0,
	.bucket_lenth = 4.65f,
	.bucket_find_current = 1800,
	.block_time = 0,
	.block_time_max = 60,
};

Chassis_Imu_Pid_t C_Follow_Pid = 
{
	.angle.kp =2.f,
	.angle.ki = 0,
    .angle.kd = 0,
	.angle.a = 1.f,
	.angle.integral_max = 10,
	.angle.out_max = 150,
	.speed.kp =0.f,//4.0,//3.5,//2.8,
	.speed.ki = 0,
    .speed.kd = 0,
	.speed.a = 1.f,
	.speed.integral_max = 0,
	.speed.out_max = 5.4,
};

Chassis_t Chassis = 
{

	.mode = C_SLEEP,

	.bucket_init = false,

	.target = &My_Chassis_Target,

	.rc_input = &Chassis_Rc,

	.follow_gimbal_pid = &C_Follow_Pid,

	.init = Chassis_Init,
	.work = Chassis_Work,
};




static void Chassis_Init(Chassis_t* p_chassis)
{
    
}

void Chassis_Work(Chassis_t* p_chassis)
{
	Chassis_Mode_Update();
	Chassis_Rc_Input(p_chassis->rc_input);
	Chassis_Target_Update(p_chassis);
	Chassis_Torque_Cal(p_chassis);
	
}


/* 遥控器梯度输入：平滑处理通道输入，避免突变 */
#define RC_STEP_CH3 3.0f  // ch3通道步长（可根据需要调整）
#define RC_STEP_CH0 1.0f  // ch0通道步长
#define RC_STEP_CH2 1.0f  // ch2通道步长
#define RC_STEP_CH1 1.0f  // ch2通道步长
static void Chassis_Rc_Input(Chassis_Rc_Input_t* rc_input)
{
	 // 读取原始遥控器输入（目标值）
    float ch3_target = rc_sensor.info->ch3;
    float ch0_target = rc_sensor.info->ch0;
    float ch2_target = rc_sensor.info->ch2;
	float ch1_target = rc_sensor.info->ch1;
	
    // 1. ch3通道平滑处理：向目标值逼近，单次变化不超过步长
	rc_input->ch3_now = step_limit_filter(ch3_target, rc_input->ch3_last, RC_STEP_CH3);
	rc_input->ch3_last = rc_input->ch3_now;  // 更新上一次值

	// 2. ch0通道平滑处理
	rc_input->ch0_now = step_limit_filter(ch0_target, rc_input->ch0_last, RC_STEP_CH0);
	rc_input->ch0_last = rc_input->ch0_now;

	// 3. ch2通道平滑处理（逻辑同ch0）
	rc_input->ch2_now = step_limit_filter(ch2_target, rc_input->ch2_last, RC_STEP_CH2);
	rc_input->ch2_last = rc_input->ch2_now;

	// 4. ch1通道平滑处理（逻辑同ch0）
	rc_input->ch1_now = step_limit_filter(ch1_target, rc_input->ch1_last, RC_STEP_CH1);
	rc_input->ch1_last = rc_input->ch1_now;

}


/**
  * @brief  yaw陀螺仪模式PID控制计算，跟随yaw轴电机零点,注意方向
  * @param  Link_Var_t* Link_Var
  * @retval None
  */
static void Yaw_Imu_Control(Chassis_t* p_chassis)
{
	pid_ctrl_t *imu = &p_chassis->follow_gimbal_pid->angle;
	imu->target = p_chassis->target->yaw_angle;
	imu->measure = imu_sensor.info->base_info.yaw;
	pid_err_cal(imu);
	imu->err = half_cycle(imu->err, 360);
	single_pid_ctrl(imu);
}

static void Screen_Cal(Chassis_t* p_chassis)
{
	Motor_Group.motor[SCREEN_L]->single_set_speed(Motor_Group.motor[SCREEN_L]);
	Motor_Group.motor[SCREEN_R]->single_set_speed(Motor_Group.motor[SCREEN_R]);
	
}
static void Bucket_Cal(Chassis_t* p_chassis)
{
	if(!p_chassis->bucket_init)
	{
		Motor[BUCKET].ctrl->speed_ctrl->target = p_chassis->target->bucket_speed;
		Motor[BUCKET].single_set_speed(&Motor[BUCKET]);
		block_check(p_chassis);
	}else
	{
		Motor[BUCKET].tx_info->torque = all_pid_calc(Motor[BUCKET].ctrl->angle_ctrl_outer, Motor[BUCKET].ctrl->angle_ctrl_inner, Motor[BUCKET].ctrl->angle_ctrl_outer->target,
					 Motor[BUCKET].rx_info->motor_angle_sum, Motor[BUCKET].rx_info->speed, -1.f, 0);
	}
	
}

/**
  * @brief  遥控控制前进旋转（控速度）
  * @param  My_Balance_t* My_Balance
  * @param  Chassis_t* p_chassis
  * @retval None
  */
static void Chassis_Target_Update(Chassis_t* p_chassis)
{
	switch(Car.ctrl)
	{	
		case RC_CTRL:
			
				
			p_chassis->target->speed = (p_chassis->rc_input->ch1_now/660.f) * p_chassis->target->speed_max;
			p_chassis->target->cycle_speed = (p_chassis->rc_input->ch0_now/660.f) * p_chassis->target->cycle_max;

			p_chassis->target->yaw_angle -= (rc_sensor.info->ch0/660.f) * MAX_SPIN_SPEED *TIME_STEP;
			p_chassis->target->yaw_angle = half_cycle(p_chassis->target->yaw_angle, 360);
			if(Car.flag.screen)
			{
				Motor_Group.motor[SCREEN_L]->ctrl->speed_ctrl->target = -p_chassis->target->screen_speed;
				Motor_Group.motor[SCREEN_R]->ctrl->speed_ctrl->target = p_chassis->target->screen_speed;
			}
			else
			{
				Motor_Group.motor[SCREEN_L]->ctrl->speed_ctrl->target = 0;
				Motor_Group.motor[SCREEN_R]->ctrl->speed_ctrl->target = 0;
			}
			if(Car.flag.bucket)
			{
				Motor[BUCKET].ctrl->angle_ctrl_outer->target = p_chassis->target->bucket_on;
			}else
			{
				Motor[BUCKET].ctrl->angle_ctrl_outer->target = p_chassis->target->bucket_off;
			}

			
			break;
		case VISION_CTRL:

		break;
	}

}

void Chassis_Torque_Cal(Chassis_t *p_chassis)
{
	Screen_Cal(p_chassis);
	Bucket_Cal(p_chassis);
	switch(p_chassis->mode)
	{
		case C_SLEEP:
		Motor_Group.group_sleep(&Motor_Group);	
		p_chassis->target->speed = 0;
		p_chassis->target->cycle_speed = 0;
		p_chassis->target->yaw_angle = imu_sensor.info->base_info.yaw;
		break;
		case C_INT:
			break;
		case C_IMU:
			Yaw_Imu_Control(p_chassis);
			Motor_Group.motor[WHEEL_L]->ctrl->speed_ctrl->target = -p_chassis->target->speed-p_chassis->follow_gimbal_pid->angle.out;
			Motor_Group.motor[WHEEL_L]->single_set_speed(Motor_Group.motor[WHEEL_L]);

			Motor_Group.motor[WHEEL_R]->ctrl->speed_ctrl->target = +p_chassis->target->speed-p_chassis->follow_gimbal_pid->angle.out;
			Motor_Group.motor[WHEEL_R]->single_set_speed(Motor_Group.motor[WHEEL_R]);
			break;
		case C_MEC:
			p_chassis->target->yaw_angle = imu_sensor.info->base_info.yaw;
			Motor_Group.motor[WHEEL_L]->ctrl->speed_ctrl->target = -p_chassis->target->speed + p_chassis->target->cycle_speed;
			Motor_Group.motor[WHEEL_L]->single_set_speed(Motor_Group.motor[WHEEL_L]);
			Motor_Group.motor[WHEEL_R]->ctrl->speed_ctrl->target = +(p_chassis->target->speed + p_chassis->target->cycle_speed);
			Motor_Group.motor[WHEEL_R]->single_set_speed(Motor_Group.motor[WHEEL_R]);

			break;
	}
	
}

void Chassis_Mode_Update(void)
{
	Chassis.last_mode = Chassis.mode;

	switch(Car.mode)
	{
		case Sleep_Mode:
			
			Chassis.mode = C_SLEEP;
		break;
		case Init_Mode:
			Chassis.mode = C_INT;
			break;
		case Mec_Mode:
			Chassis.mode = C_MEC;
		break;
		case Imu_Mode:
			Chassis.mode = C_IMU;
		break;
	}

}
float torque_current_raw = 0;
/*堵转检测*/
static void block_check(Chassis_t* p_chassis)
{
	torque_current_raw = Motor[BUCKET].rx_info->torque_current_raw;
    if (abs(Motor[BUCKET].rx_info->torque_current_raw) >= p_chassis->target->bucket_find_current)
	{
		/*堵转判断*/
		if(p_chassis->target->block_time >= p_chassis->target->block_time_max)
		{
			p_chassis->target->block_time = 0;

			p_chassis->target->bucket_off = Motor[BUCKET].rx_info->motor_angle_sum-0.05f;
			p_chassis->target->bucket_on = p_chassis->target->bucket_off - p_chassis->target->bucket_lenth;

			p_chassis->bucket_init = true;
		}
		else
		{
			p_chassis->target->block_time ++;
		}
				
	}else
	{
		p_chassis->target->block_time = 0;
	}
}
