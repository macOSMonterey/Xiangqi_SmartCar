#include "stm32f4xx_hal.h"                  // Device header
#include "math.h"
#include "Motors.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"
#include "referee.h"
#include <stdint.h>
#include "filter.h"

EMA1D_t EMA1D_D;
Motor_t motor[4];
Chassis_t Chassis_Move;
 /**
  * @brief 限幅函数
  */
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

void STBY_1(uint8_t BitValue)
{
	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_7,(GPIO_PinState)BitValue);
}

void STBY_2(uint8_t BitValue)
{
	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_8,(GPIO_PinState)BitValue);
}

void PID_Init(pid_type_def *pid, float maxout, float max_iout, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
	pid->set = 0;
    pid->max_iout = max_iout;
    pid->max_out = maxout;
}

void Motors_Init(void)
{
	STBY_1(1);
	STBY_2(1);
	motor[0].motor_hw.dir_port1=GPIOC;
	motor[0].motor_hw.dir_pin1=GPIO_PIN_4;
	motor[0].motor_hw.dir_port2=GPIOC;
	motor[0].motor_hw.dir_pin2=GPIO_PIN_5;
	motor[0].motor_hw.htim_encoder=&htim1;
	motor[0].motor_hw.htim_pwm=&htim9;
	motor[0].motor_hw.pwm_channel=TIM_CHANNEL_1;

	motor[1].motor_hw.dir_port1=GPIOB;
	motor[1].motor_hw.dir_pin1=GPIO_PIN_0;
	motor[1].motor_hw.dir_port2=GPIOB;
	motor[1].motor_hw.dir_pin2=GPIO_PIN_1;
	motor[1].motor_hw.htim_encoder=&htim2;
	motor[1].motor_hw.htim_pwm=&htim9;
	motor[1].motor_hw.pwm_channel=TIM_CHANNEL_2;

	motor[2].motor_hw.dir_port1=GPIOE;
	motor[2].motor_hw.dir_pin1=GPIO_PIN_13;
	motor[2].motor_hw.dir_port2=GPIOE;
	motor[2].motor_hw.dir_pin2=GPIO_PIN_14;
	motor[2].motor_hw.htim_encoder=&htim3;
	motor[2].motor_hw.htim_pwm=&htim12;
	motor[2].motor_hw.pwm_channel=TIM_CHANNEL_1;

	motor[3].motor_hw.dir_port1=GPIOE;
	motor[3].motor_hw.dir_pin1=GPIO_PIN_15;
	motor[3].motor_hw.dir_port2=GPIOB;
	motor[3].motor_hw.dir_pin2=GPIO_PIN_10;
	motor[3].motor_hw.htim_encoder=&htim4;
	motor[3].motor_hw.htim_pwm=&htim12;
	motor[3].motor_hw.pwm_channel=TIM_CHANNEL_2;

	PID_Init(&(motor[0].motor_speed_pid),Motor1_SPEED_PID_MAX_OUT, Motor1_SPEED_PID_MAX_IOUT, Motor1_SPEED_PID_KP, Motor1_SPEED_PID_KI,Motor1_SPEED_PID_KD);
	PID_Init(&(motor[0].motor_pos_pid),Motor1_POS_PID_MAX_OUT, Motor1_POS_PID_MAX_IOUT, Motor1_POS_PID_KP, Motor1_POS_PID_KI,Motor1_POS_PID_KD);
	PID_Init(&(motor[1].motor_speed_pid),Motor2_SPEED_PID_MAX_OUT, Motor2_SPEED_PID_MAX_IOUT, Motor2_SPEED_PID_KP, Motor2_SPEED_PID_KI,Motor2_SPEED_PID_KD);
	PID_Init(&(motor[1].motor_pos_pid),Motor2_POS_PID_MAX_OUT, Motor2_POS_PID_MAX_IOUT, Motor2_POS_PID_KP, Motor2_POS_PID_KI,Motor2_POS_PID_KD);
	PID_Init(&(motor[2].motor_speed_pid),Motor3_SPEED_PID_MAX_OUT, Motor3_SPEED_PID_MAX_IOUT, Motor3_SPEED_PID_KP, Motor3_SPEED_PID_KI,Motor3_SPEED_PID_KD);
	PID_Init(&(motor[2].motor_pos_pid),Motor3_POS_PID_MAX_OUT, Motor3_POS_PID_MAX_IOUT, Motor3_POS_PID_KP, Motor3_POS_PID_KI,Motor3_POS_PID_KD);
	PID_Init(&(motor[3].motor_speed_pid),Motor4_SPEED_PID_MAX_OUT, Motor4_SPEED_PID_MAX_IOUT, Motor4_SPEED_PID_KP, Motor4_SPEED_PID_KI,Motor4_SPEED_PID_KD);
	PID_Init(&(motor[3].motor_pos_pid),Motor4_POS_PID_MAX_OUT, Motor4_POS_PID_MAX_IOUT, Motor4_POS_PID_KP, Motor4_POS_PID_KI,Motor4_POS_PID_KD);

	PID_Init(&(Chassis_Move.Chassis_POS_X_PID),Chassis_POS_X_PID_MAX_OUT, Chassis_POS_X_PID_MAX_IOUT, Chassis_POS_X_PID_KP, Chassis_POS_X_PID_KI,Chassis_POS_X_PID_KD);
	PID_Init(&(Chassis_Move.Chassis_POS_Y_PID),Chassis_POS_Y_PID_MAX_OUT, Chassis_POS_Y_PID_MAX_IOUT, Chassis_POS_Y_PID_KP, Chassis_POS_Y_PID_KI,Chassis_POS_Y_PID_KD);
	PID_Init(&(Chassis_Move.Chassis_POS_Z_PID),Chassis_POS_Z_PID_MAX_OUT, Chassis_POS_Z_PID_MAX_IOUT, Chassis_POS_Z_PID_KP, Chassis_POS_Z_PID_KI,Chassis_POS_Z_PID_KD);
	
	ema_Init(&EMA1D_D,0.1, 0);
	Kalman1D_Init(&(motor[0].motor_speed_filter), 0.2, 2.0, 0);
	Kalman1D_Init(&(motor[1].motor_speed_filter), 0.2, 2.0, 0);
	Kalman1D_Init(&(motor[2].motor_speed_filter), 0.2, 2.0, 0);
	Kalman1D_Init(&(motor[3].motor_speed_filter), 0.2, 2.0, 0);

	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL); 
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); 
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); 
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); 

	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim12,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim12,TIM_CHANNEL_2);
}

void PWM_SetCompare(Motor_t* motor)
{
	__HAL_TIM_SET_COMPARE(motor->motor_hw.htim_pwm, motor->motor_hw.pwm_channel,motor->motor_st.pwm_output); 
}

void Encoder_Get(Motor_t *motor)
{
	motor->motor_st.encoder_count = (int16_t)__HAL_TIM_GET_COUNTER(motor->motor_hw.htim_encoder);
	motor->motor_st.current_pos+=motor->motor_st.encoder_count/4680.0*M_PI*0.06*100;
	__HAL_TIM_SET_COUNTER(motor->motor_hw.htim_encoder, 0);
}

void Encoder_to_rpm(Motor_t *motor,uint16_t T_ms)
{
	if (T_ms == 0) return;
	motor->motor_st.current_rpm=motor->motor_st.encoder_count/4680.0/(T_ms/60000.0);
}

void Encoder_to_Speed(Motor_t *motor,uint16_t T_ms)
{
	motor->motor_st.current_speed=motor->motor_st.encoder_count/4680.0/(T_ms/1000.0)*M_PI*0.06*100;
	motor->motor_st.current_speed=kalman_filter(&(motor->motor_speed_filter), motor->motor_st.current_speed);
}

void Motor_Ctrl(Motor_t *motor)
{
	if(motor->motor_speed_pid.out>0)
	{
		HAL_GPIO_WritePin(motor->motor_hw.dir_port1,motor->motor_hw.dir_pin1,GPIO_PIN_SET);
		HAL_GPIO_WritePin(motor->motor_hw.dir_port2,motor->motor_hw.dir_pin2,GPIO_PIN_RESET);
	}
	else
	{
		HAL_GPIO_WritePin(motor->motor_hw.dir_port1,motor->motor_hw.dir_pin1,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(motor->motor_hw.dir_port2,motor->motor_hw.dir_pin2,GPIO_PIN_SET);
	}
	motor->motor_st.pwm_output=(uint16_t)round(fabs(motor->motor_speed_pid.out));
	PWM_SetCompare(motor);
}

void Chassis_Kinematics(Chassis_Speed_t *speed, Motor_t *motor, float K_rotate)
{
	float vx = speed->vx;
	float vy = speed->vy;
	float vz = speed->vz * K_rotate;

	// M0 右后
    motor[0].motor_st.target_speed =  vx - vy + vz;
	// M1 右前
	motor[1].motor_st.target_speed =  vx + vy + vz;
	// M2 左后（硬件反向，取反）
	motor[2].motor_st.target_speed = -(vx + vy - vz);
	// M3 左前（硬件反向，取反）
	motor[3].motor_st.target_speed = -(vx - vy - vz);

	LimitMax(motor[0].motor_st.target_speed, 40);
	LimitMax(motor[1].motor_st.target_speed, 40);
	LimitMax(motor[2].motor_st.target_speed, 40);
	LimitMax(motor[3].motor_st.target_speed, 40);
}

void Chassis_4_Kinematics(Chassis_Speed_t *speed, Motor_t *motor, float k_rotate)
{
    float v0 = motor[0].motor_st.current_speed;   // 右后
	float v1 = motor[1].motor_st.current_speed;   // 右前
	float v2 = motor[2].motor_st.current_speed;   // 左后
	float v3 = motor[3].motor_st.current_speed;   // 左前

	speed->vx = ( v0 + v1 - v2 - v3) * 0.25f;
	speed->vy = (-v0 + v1 - v2 + v3) * 0.25f;
	speed->vz = ( v0 + v1 + v2 + v3) / (4.0f * k_rotate);
}

float PID_calc(pid_type_def *pid,float fdb,float set)
{
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
	pid->fdb=fdb;
	pid->set=set;
    pid->error[0] = pid->set-pid->fdb;

    pid->Pout = pid->Kp * pid->error[0];
    pid->Iout += pid->Ki * pid->error[0];
    pid->Dbuf[2] = pid->Dbuf[1];
    pid->Dbuf[1] = pid->Dbuf[0];
    pid->Dbuf[0] = ema_filter(&EMA1D_D, (pid->error[0] - pid->error[1]));
    pid->Dout = pid->Kd * pid->Dbuf[0];
    LimitMax(pid->Iout, pid->max_iout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    LimitMax(pid->out, pid->max_out);
	return pid->out;
}

void Chassis_Ctrl(void)
{
	//Get_REMOTE(&(Chassis_Move.Chassis_Target_Pos.x),&(Chassis_Move.Chassis_Target_Pos.y),&(Chassis_Move.Chassis_Target_Pos.yaw));
	//Chassis_Move.Chassis_Target_Pos.x=0;
	//Chassis_Move.Chassis_Target_Pos.y=0;
	//Chassis_Move.Chassis_Target_Pos.yaw=M_PI/4;
	Chassis_Move.Chassis_Target_Speed.vx=PID_calc(&(Chassis_Move.Chassis_POS_X_PID),Chassis_Move.Chassis_Current_Pos.x,Chassis_Move.Chassis_Target_Pos.x);
	Chassis_Move.Chassis_Target_Speed.vy=PID_calc(&(Chassis_Move.Chassis_POS_Y_PID),Chassis_Move.Chassis_Current_Pos.y,Chassis_Move.Chassis_Target_Pos.y);
	Chassis_Move.Chassis_Target_Speed.vz=PID_calc(&(Chassis_Move.Chassis_POS_Z_PID),Chassis_Move.Chassis_Current_Pos.yaw,Chassis_Move.Chassis_Target_Pos.yaw);
	Chassis_Kinematics(&(Chassis_Move.Chassis_Target_Speed),motor,16.75f);
	Chassis_4_Kinematics(&(Chassis_Move.Chassis_Current_Speed),motor,16.75f);
	Chassis_Move.Chassis_Current_Pos.x+=Chassis_Move.Chassis_Current_Speed.vx*0.01;
	Chassis_Move.Chassis_Current_Pos.y+=Chassis_Move.Chassis_Current_Speed.vy*0.01;
	Chassis_Move.Chassis_Current_Pos.yaw+=Chassis_Move.Chassis_Current_Speed.vz*0.01;
	for(uint8_t i=0;i<4;i++)
	{
		//motor[i].motor_st.target_speed=PID_calc(&(motor[i].motor_pos_pid),motor[i].motor_st.current_pos,6*M_PI);
		PID_calc(&(motor[i].motor_speed_pid),motor[i].motor_st.current_speed,motor[i].motor_st.target_speed);
	}	
	for(uint8_t i=0;i<4;i++)
	Motor_Ctrl(&motor[i]);
}
