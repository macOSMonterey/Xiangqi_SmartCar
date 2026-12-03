#include "filter.h"

void ema_Init(EMA1D_t * const ema, float alpha, float init_x)
{
    if(alpha>=0&&alpha<=1)ema->alpha=alpha;
    ema->x=init_x;
}

float ema_filter(EMA1D_t * const ema, float Z)
{
    if(ema == NULL) return 0.0f;

    ema->x = ema->x + ema->alpha * (Z - ema->x);

    return ema->x;
}

void ab_filter_init(AB_FILTER_t * const ab,float init_x,float init_y,float a,float b,float dt)
{
    if(ab == NULL) return;
    ab->x  = init_x;
    ab->v  = init_y;
    ab->a1 = a;
    ab->a2 = b;
    ab->dt = dt;
}

float ab_filter(AB_FILTER_t * const ab, int16_t Z)
{
    if(ab == NULL) return 0.0f;

    float err = Z - ab->x;
    ab->x = ab->x + ab->a1 * err;
    ab->v = ab->v + ab->a2 * err;
    ab->x = ab->x + ab->v * ab->dt;

    return ab->x;
}

Kalman1D_t Kalman1D_AX,Kalman1D_AY,Kalman1D_AZ,Kalman1D_GX,Kalman1D_GY,Kalman1D_GZ;

void Kalman1D_Init(Kalman1D_t * const kf, float Q, float R, float init_x)
{
    if(kf == NULL) return;  // 空指针保护
    kf->x = init_x;
    kf->P = 1.0f;
    kf->Q = Q;
    kf->R = R;
    kf->K = 0.0f;
}

float kalman_filter(Kalman1D_t * const kf, float Z)
{
    if(kf == NULL) return 0.0f;

    // 预测协方差
    kf->P = kf->P + kf->Q;
    // 卡尔曼增益
    kf->K = kf->P / (kf->P + kf->R);
    // 状态更新
    kf->x = kf->x + kf->K * (Z - kf->x);
    // 协方差更新
    kf->P = (1.0f - kf->K) * kf->P;

    return kf->x;
}
