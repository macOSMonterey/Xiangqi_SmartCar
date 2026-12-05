#ifndef __IMU_H
#define __IMU_H

#include "stm32f4xx_hal.h"

#define T_dt 0.01f
#define Q_Delta_X 0.1f
#define Q_Delta_Y 0.1f
#define Q_Delta_Z 0.1f
#define R_Delta_AX 0.026f
#define R_Delta_AY 0.0036f
#define R_Delta_VX 0.001f
#define R_Delta_VY 0.001f
#define R_Delta_WZ 0.001f
#define R_Delta_GZ 0.1f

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
