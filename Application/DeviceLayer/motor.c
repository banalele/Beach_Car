
/* Includes ------------------------------------------------------------------*/
#include "motor.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;


pid_ctrl_t wheel_speed_pid[MOTOR_CNT] = {
	[WHEEL_L] = {
	  .kp = 1.25,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 5.4,
	
	},
	[WHEEL_R] = {
	  .kp = 1.25,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 5.4,
	
	},
	[SCREEN] = {
	  .kp = 1.25,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 5.4,
	
	},
	[BUCKET] = {
	  .kp =0.5,// 1,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 2,
	},

};

pid_ctrl_t wheel_angle_inn_pid[MOTOR_CNT] = {
	[WHEEL_L] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 0,
	
	},
	[WHEEL_R] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 0,
	
	},
	[SCREEN] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 0,
	
	},
	[BUCKET] = {
		.kp = 0.3,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 2,
	
	},

};

pid_ctrl_t wheel_angle_out_pid[MOTOR_CNT] = {
	[WHEEL_L] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 3.8,
	
	},
	[WHEEL_R] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 3.8,
	
	},
	[SCREEN] = {
		.kp = 0,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 3.8,
	
	},
	[BUCKET] = {
		.kp = 10,
	  .ki = 0,
	  .kd = 0,
	  .integral_max = 0,
	  .out_max = 5,
	
	},

};


Motor_RM_Born_Info_t wheel_born_info[MOTOR_CNT] = {
	[WHEEL_L] = {
		.order_correction = 0,
		.rxId = 0,
		.stdId = 0x200,
	  .type = _3508_Reduction,
	  .hcan = &hfdcan1
	
	},
	[WHEEL_R] = {
		.order_correction = 0,
		.rxId = 1,
		.stdId = 0x200,
	  .type = _3508_Reduction,
	  .hcan = &hfdcan1,
	
	},
	[SCREEN] = {
		.order_correction = 0,
		.rxId = 2,
		.stdId = 0x200,
	  .type = _3508_Reduction,
	  .hcan = &hfdcan1,
	
	},
	[BUCKET] = {
		.order_correction = 0,
		.rxId = 3,
		.stdId = 0x200,
	  .type = _3508_Reduction,
	  .hcan = &hfdcan1,
	
	},

};


Motor_RM_Rx_Info_t   wheel_rx_info[MOTOR_CNT];
Motor_RM_Tx_Info_t   wheel_tx_info[MOTOR_CNT];
Motor_RM_State_t     wheel_state[MOTOR_CNT];
Motor_RM_Ctrl_Info_t wheel_ctrl_info[MOTOR_CNT] = {
	[WHEEL_L] = {
	  .angle_ctrl_inner = &wheel_angle_inn_pid[WHEEL_L],
		.angle_ctrl_outer = &wheel_angle_out_pid[WHEEL_L],
	  .speed_ctrl = &wheel_speed_pid[WHEEL_L],
	},
	[WHEEL_R] = {
	  .angle_ctrl_inner = &wheel_angle_inn_pid[WHEEL_R],
		.angle_ctrl_outer = &wheel_angle_out_pid[WHEEL_R],
	  .speed_ctrl = &wheel_speed_pid[WHEEL_R],
	},
	[SCREEN] = {
	  .angle_ctrl_inner = &wheel_angle_inn_pid[SCREEN],
		.angle_ctrl_outer = &wheel_angle_out_pid[SCREEN],
	  .speed_ctrl = &wheel_speed_pid[SCREEN],
	},
	[BUCKET] = {
	  .angle_ctrl_inner = &wheel_angle_inn_pid[BUCKET],
		.angle_ctrl_outer = &wheel_angle_out_pid[BUCKET],
	  .speed_ctrl = &wheel_speed_pid[BUCKET],
	},

};


Motor_RM_t Motor[MOTOR_CNT] = {
	[WHEEL_L] = {
	 .born_info = &wheel_born_info[WHEEL_L],
	 .rx_info = &wheel_rx_info[WHEEL_L],
	 .tx_info = &wheel_tx_info[WHEEL_L],
	 .state = &wheel_state[WHEEL_L],
	 .ctrl = &wheel_ctrl_info[WHEEL_L],
	 .single_init = RM_Motor_Init,	
	},
	[WHEEL_R] = {
	 .born_info = &wheel_born_info[WHEEL_R],
	 .rx_info = &wheel_rx_info[WHEEL_R],
	 .tx_info = &wheel_tx_info[WHEEL_R],
	 .state = &wheel_state[WHEEL_R],
	 .ctrl = &wheel_ctrl_info[WHEEL_R],
	 .single_init = RM_Motor_Init,	
	},
	[SCREEN] = {
	 .born_info = &wheel_born_info[SCREEN],
	 .rx_info = &wheel_rx_info[SCREEN],
	 .tx_info = &wheel_tx_info[SCREEN],
	 .state = &wheel_state[SCREEN],
	 .ctrl = &wheel_ctrl_info[SCREEN],
	 .single_init = RM_Motor_Init,	
	},
	[BUCKET] = {
	 .born_info = &wheel_born_info[BUCKET],
	 .rx_info = &wheel_rx_info[BUCKET],
	 .tx_info = &wheel_tx_info[BUCKET],
	 .state = &wheel_state[BUCKET],
	 .ctrl = &wheel_ctrl_info[BUCKET],
	 .single_init = RM_Motor_Init,	
	},
	

};


Motor_RM_Group_t Motor_Group = {
	.motor[WHEEL_L] = &Motor[WHEEL_L],
	.motor[WHEEL_R] = &Motor[WHEEL_R],
	.motor[SCREEN] = &Motor[SCREEN],
	.motor[BUCKET] = &Motor[BUCKET],
	.stdId = 0x200,
  .hcan = &hfdcan1,
  .group_init = RM_Group_Motor_Init,


};



/* Exported functions --------------------------------------------------------*/
void rm_motor_list_init()
{
	/*电机信息初始化*/
	Motor_Group.group_init(&Motor_Group);
}

void kt_motor_list_init()
{
	
	
	
}
void dm_motor_list_init()
{
	
}

void ht_motor_list_init()
{
	
	
}

void rm_motor_list_heart_beat()
{
  Motor_Group.group_heartbeat(&Motor_Group);
}


