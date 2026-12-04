#ifndef __IMU_H
#define __IMU_H

#include "stm32f4xx_hal.h"

#define T_dt 0.01f
#define Q_Delta_X 0.1f
#define Q_Delta_Y 0.1f
#define Q_Delta_Z 0.1f
#define R_Delta_AX 0.1f
#define R_Delta_AY 0.1f
#define R_Delta_VX 0.01f
#define R_Delta_VY 0.01f
#define R_Delta_WZ 0.01f
#define R_Delta_GZ 0.1f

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

    uint16_t still_samples;
    uint8_t attitude_valid;
} PlanarMotion_t;

extern PlanarMotion_t planar_motion;

void PlanarMotion_Init(PlanarMotion_t *state,float dt,float Delta_X,float Delta_Y,float Delta_Z,float Delta_AX,float Delta_AY,float Delta_VX,float Delta_VY,float Delta_WZ,float Delta_GZ);
void PlanarMotion_Reset(PlanarMotion_t *state, float yaw_rad);
void PlanarMotion_Update(PlanarMotion_t *state,float ax_mes,float ay_mes,float vx_mes,float vy_mes,float wz_mes,float gz_mes);

#endif
