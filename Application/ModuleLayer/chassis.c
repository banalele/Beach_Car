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


Chassis_Rc_Input_t Chassis_Rc = {0};

Chassis_Target_t My_Chassis_Target = 
{
	.speed = 0.f,
	.speed_max = 50.f,
	.cycle_speed = 0.f,
	.cycle_max = 25.f,
};

Chassis_Imu_Pid_t C_Follow_Pid = 
{
	.angle.kp =0.f,//4.0,//3.5,//2.8,
	.angle.ki = 0,
    .angle.kd = 0,
	.angle.a = 1.f,
	.angle.integral_max = 10,
	.angle.out_max = 10,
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
	all_pid_calc(&p_chassis->follow_gimbal_pid->angle,&p_chassis->follow_gimbal_pid->speed,p_chassis->target->yaw_angle,
		imu_sensor.info->base_info.yaw,imu_sensor.info->base_info.rate_yaw,1.f,3);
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
			p_chassis->target->yaw_angle = half_cycle(p_chassis->target->yaw_angle, 2*PI);
			break;
		case VISION_CTRL:

		break;
	}

}

void Chassis_Torque_Cal(Chassis_t *p_chassis)
{
	switch(p_chassis->mode)
	{
		case C_SLEEP:
		Motor_Group.group_sleep(&Motor_Group);	
		break;
		case C_IMU:
			Yaw_Imu_Control(p_chassis);
			Motor_Group.motor[WHEEL_L]->ctrl->speed_ctrl->target = p_chassis->target->speed;
			Motor_Group.motor[WHEEL_L]->single_set_speed(Motor_Group.motor[WHEEL_L]);
			Motor_Group.motor[WHEEL_L]->tx_info->torque += p_chassis->follow_gimbal_pid->speed.out;
			Motor_Group.motor[WHEEL_R]->ctrl->speed_ctrl->target = -(p_chassis->target->speed);
			Motor_Group.motor[WHEEL_R]->single_set_speed(Motor_Group.motor[WHEEL_R]);
			Motor_Group.motor[WHEEL_L]->tx_info->torque -= p_chassis->follow_gimbal_pid->speed.out;
		break;
		case C_MEC:
			p_chassis->target->yaw_angle = imu_sensor.info->base_info.yaw;
			Motor_Group.motor[WHEEL_L]->ctrl->speed_ctrl->target = p_chassis->target->speed + p_chassis->target->cycle_speed;
			Motor_Group.motor[WHEEL_L]->single_set_speed(Motor_Group.motor[WHEEL_L]);
			Motor_Group.motor[WHEEL_R]->ctrl->speed_ctrl->target = -(p_chassis->target->speed - p_chassis->target->cycle_speed);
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
			break;
		case Mec_Mode:
			Chassis.mode = C_MEC;
		break;
		case Imu_Mode:
			Chassis.mode = C_IMU;
		break;
	}

}


