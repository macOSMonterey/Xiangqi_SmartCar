#ifndef __IMU_H
#define __IMU_H

#include "stm32f4xx_hal.h"

typedef struct
{
    float X[2];   // X[0]=yaw, X[1]=gyro_bias
    float P[2][2];
    float Q[2][2];
    float R;
    float dt;
} YawKF2_t;

/*
 * 约定：
 *   车体 X 向前，Y 向左，Z 向上。
 *   世界坐标 X/Y 在复位时与车体坐标重合。
 *   yaw_rad 逆时针（向左转）为正。
 *
 * 如果 MPU6050 安装方向不同，优先修改下面的三个符号；
 * 如果 X/Y 互换，则应交换调用时的 X/Y 参数。
 */
#define PLANAR_IMU_X_SIGN   (+1.0f)
#define PLANAR_IMU_Y_SIGN   (+1.0f)
#define PLANAR_IMU_Z_SIGN   (+1.0f)
#define PLANAR_IMU_GYRO_X_SIGN (+1.0f)
#define PLANAR_IMU_GYRO_Y_SIGN (+1.0f)
#define PLANAR_IMU_GYRO_Z_SIGN (+1.0f)

typedef struct
{
    float yaw_rad;               /* 相对上电方向的航向角 */
    float x_m;                   /* 世界坐标位置，米 */
    float y_m;

    float vx_mps;                /* 世界坐标速度，m/s */
    float vy_mps;

    float ax_world_mps2;         /* 世界坐标加速度，m/s^2 */
    float ay_world_mps2;

    float accel_bias_x_mps2;     /* 静止时学习到的加速度零偏 */
    float accel_bias_y_mps2;
    float gyro_bias_z_rad_s;     /* 静止时学习到的陀螺零偏 */

    float roll_rad;              /* 用于去除重力分量 */
    float pitch_rad;

    float last_ax_world_mps2;
    float last_ay_world_mps2;
    float last_yaw_rate_rad_s;

    uint16_t still_samples;
    uint8_t attitude_valid;
    uint8_t stationary;
} PlanarMotion_t;

extern PlanarMotion_t planar_motion;

void PlanarMotion_Init(PlanarMotion_t *state);
void PlanarMotion_Reset(PlanarMotion_t *state, float yaw_rad);
void PlanarMotion_Update(PlanarMotion_t *state,
                         float ax_mps2,
                         float ay_mps2,
                         float az_mps2,
                         float gx_dps,
                         float gy_dps,
                         float gz_dps,
                         float dt_s);

void YawKF2_Init(YawKF2_t *kf, float dt, float Q_yaw, float Q_bias, float R_yaw);
void YawKF2_Run(YawKF2_t *kf, float z[2], uint8_t obs_valid);

#endif
