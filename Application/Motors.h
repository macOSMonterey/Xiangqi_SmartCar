#ifndef __Motors_H
#define __Motors_H
#include "stm32f4xx_hal.h"                  // Device header
#include "filter.h"

#define Motor1_SPEED_PID_KP        40.0f
#define Motor1_SPEED_PID_KI        0.8f
#define Motor1_SPEED_PID_KD        0.0f
#define Motor1_SPEED_PID_MAX_OUT   999.0f
#define Motor1_SPEED_PID_MAX_IOUT  200.0f

#define Motor1_POS_PID_KP        20.0f
#define Motor1_POS_PID_KI        0.0f
#define Motor1_POS_PID_KD        0.0f
#define Motor1_POS_PID_MAX_OUT   10.0f
#define Motor1_POS_PID_MAX_IOUT  1.0f

#define Motor2_SPEED_PID_KP        40.0f
#define Motor2_SPEED_PID_KI        0.8f
#define Motor2_SPEED_PID_KD        0.0f
#define Motor2_SPEED_PID_MAX_OUT   999.0f
#define Motor2_SPEED_PID_MAX_IOUT  200.0f

#define Motor2_POS_PID_KP        20.0f
#define Motor2_POS_PID_KI        0.0f
#define Motor2_POS_PID_KD        0.0f
#define Motor2_POS_PID_MAX_OUT   10.0f
#define Motor2_POS_PID_MAX_IOUT  1.0f

#define Motor3_SPEED_PID_KP        40.0f
#define Motor3_SPEED_PID_KI        0.8f
#define Motor3_SPEED_PID_KD        0.0f
#define Motor3_SPEED_PID_MAX_OUT   999.0f
#define Motor3_SPEED_PID_MAX_IOUT  200.0f

#define Motor3_POS_PID_KP        20.0f
#define Motor3_POS_PID_KI        0.0f
#define Motor3_POS_PID_KD        0.0f
#define Motor3_POS_PID_MAX_OUT   10.0f
#define Motor3_POS_PID_MAX_IOUT  1.0f

#define Motor4_SPEED_PID_KP        40.0f
#define Motor4_SPEED_PID_KI        0.8f
#define Motor4_SPEED_PID_KD        0.0f
#define Motor4_SPEED_PID_MAX_OUT   999.0f
#define Motor4_SPEED_PID_MAX_IOUT  200.0f

#define Motor4_POS_PID_KP        20.0f
#define Motor4_POS_PID_KI        0.0f
#define Motor4_POS_PID_KD        0.0f
#define Motor4_POS_PID_MAX_OUT   10.0f
#define Motor4_POS_PID_MAX_IOUT  1.0f

#define Chassis_POS_X_PID_KP        3.0f
#define Chassis_POS_X_PID_KI        0.0f
#define Chassis_POS_X_PID_KD        0.0f
#define Chassis_POS_X_PID_MAX_OUT   40.0f
#define Chassis_POS_X_PID_MAX_IOUT  1.0f

#define Chassis_POS_Y_PID_KP        3.0f
#define Chassis_POS_Y_PID_KI        0.0f
#define Chassis_POS_Y_PID_KD        0.0f
#define Chassis_POS_Y_PID_MAX_OUT   40.0f
#define Chassis_POS_Y_PID_MAX_IOUT  1.0f

#define Chassis_POS_Z_PID_KP        3.0f
#define Chassis_POS_Z_PID_KI        0.0f
#define Chassis_POS_Z_PID_KD        0.0f
#define Chassis_POS_Z_PID_MAX_OUT   1.0f
#define Chassis_POS_Z_PID_MAX_IOUT  1.0f

// ================= 第一层：硬件接口层 =================
// 负责管理所有的物理引脚、定时器句柄
typedef struct {
    TIM_HandleTypeDef *htim_pwm;     // PWM定时器句柄
    uint32_t pwm_channel;            // PWM通道
    
    GPIO_TypeDef *dir_port1;         // 方向引脚1端口
    uint16_t dir_pin1;               // 方向引脚1
    GPIO_TypeDef *dir_port2;         // 方向引脚2端口
    uint16_t dir_pin2;               // 方向引脚2
    
    TIM_HandleTypeDef *htim_encoder; // 编码器定时器句柄
} Motor_Hardware_t;

// ================= 第二层：状态数据层 =================
// 负责记录电机的目标值、实际值、累计里程等
typedef struct {
    float target_speed;        // 目标速度（设定值）cm/s
    float current_speed;       // 当前速度（测量值）cm/s
    float target_pos;        // 目标速度（设定值）cm
    float current_pos;       // 当前速度（测量值）cm
    float current_rpm;       // 当前转速（测量值）r/min
    int16_t pwm_output;          // 当前PWM输出值
    
    int16_t encoder_count;  // 当前的编码器读数
} Motor_Status_t;

// ================= 第三层：闭环控制层 =================
// 负责PID算法相关的参数和状态
typedef struct
{
    uint8_t mode;
    //PID 三参数
    float Kp;
    float Ki;
    float Kd;

    float max_out;  //最大输出
    float max_iout; //最大积分输出

    float set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];  //微分项 0最新 1上一次 2上上次
    float error[3]; //误差项 0最新 1上一次 2上上次

} pid_type_def;

// ================= 主电机结构体（嵌套以上三层）=================
typedef struct {
    Motor_Hardware_t motor_hw;  // 包含硬件接口
    Motor_Status_t   motor_st;  // 包含状态数据
    pid_type_def  motor_pos_pid;// 包含控制算法
    pid_type_def  motor_speed_pid;// 包含控制算法
    Kalman1D_t motor_speed_filter;
} Motor_t;

// 定义整车运动状态结构体
typedef struct {
    float x;      // 世界坐标 X 位置 (cm)
    float y;      // 世界坐标 Y 位置 (cm)
    float yaw;    // 航向角 (rad) 逆时针为正
} Chassis_Pos_t;

typedef struct {
    float vx;      // 前后平移速度 (cm/s) 前为正
    float vy;      // 左右平移速度 (cm/s) 左为正
    float vz;      // 自转速度 (rad/s 或 自定义单位) 逆时针为正
} Chassis_Speed_t;

typedef struct {
    pid_type_def Chassis_POS_X_PID;
    pid_type_def Chassis_POS_Y_PID;
    pid_type_def Chassis_POS_Z_PID;
    Chassis_Pos_t Chassis_Target_Pos;
    Chassis_Pos_t Chassis_Current_Pos;
    Chassis_Speed_t Chassis_Target_Speed;
    Chassis_Speed_t Chassis_Current_Speed;
} Chassis_t;

extern Chassis_t Chassis_Move;

void Motors_Init(void);

void Encoder_Get(Motor_t *motor);
void Encoder_to_rpm(Motor_t *motor,uint16_t T_ms);
void Encoder_to_Speed(Motor_t *motor,uint16_t T_ms);

void Chassis_Ctrl(void);

#endif
