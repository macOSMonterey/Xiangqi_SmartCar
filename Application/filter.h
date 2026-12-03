#ifndef __filter_H
#define __filter_H

#include "main.h"

// 一阶EMA
typedef struct {
    float x;      // 滤波状态（上一周期的输出）
    float alpha;  // 滤波系数 (0.0 ~ 1.0)
} EMA1D_t;

// 二阶EMA（两级一阶EMA串联，常用的二阶指数滤波）
typedef struct
{
    float x;    // 位置输出
    float v;    // 速度项
    float a1;   // x 更新系数
    float a2;   // v 更新系数
    float dt;   // 时间步长，对应原来0.001
} AB_FILTER_t;

typedef struct
{
    float x;    // 状态输出（滤波结果）
    float P;    // 协方差
    float Q;    // 过程噪声
    float R;    // 观测噪声
    float K;    // 卡尔曼增益
} Kalman1D_t;
/*
float ab_filter(int16_t Z);
*/
void Kalman1D_Init(Kalman1D_t * const kf, float Q, float R, float init_x);
float kalman_filter(Kalman1D_t * const kf, float Z);

void ema_Init(EMA1D_t * const ema, float alpha, float init_x);
float ema_filter(EMA1D_t * const ema, float Z);

#endif
