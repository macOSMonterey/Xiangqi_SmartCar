#include "IMU.h"
#include "math.h"
#include "string.h"
#include "arm_math.h"
#include <stdint.h>

float32_t X_buf[8];  // 8×1
float32_t A_buf[64]; // 8×8
float32_t A_T_buf[64]; // 8×8
float32_t AP_buf[64]; // 8×8
float32_t P_buf[64]; // 8×8
float32_t APA_T_buf[64]; // 8×8
float32_t Q_buf[64]; // 8×8
float32_t H_buf[48]; // 6×8
float32_t HP_buf[48]; // 6×8
float32_t H_T_buf[48]; // 8×6
float32_t HPH_T_buf[36]; // 6×6
float32_t S_buf[36]; // 6×6
float32_t PH_T_buf[48]; // 8×6
float32_t R_buf[36]; // 6×6
float32_t K_buf[48]; // 8×6
float32_t HX_buf[6]; // 6×1
float32_t Z_buf[6]; // 6×1
float32_t Z_HX_buf[6]; // 6×1
float32_t KZ_HX_buf[8]; // 8×1
float32_t I_buf[64]; // 8×8
float32_t KH_buf[64]; // 8×8
float32_t I_KH_buf[64]; // 8×8

arm_matrix_instance_f32 X,A,A_T,AP,P,APA_T,Q,R,H,HP,H_T,HPH_T,S,PH_T,K,HX,Z,Z_HX,KZ_HX,I,KH,I_KH;

static float wrap_pi(float ang)
{
    while(ang >  M_PI) ang -= 2.0f * M_PI;
    while(ang < -M_PI) ang += 2.0f * M_PI;
    return ang;
}

PlanarMotion_t planar_motion;

static float planar_clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void PlanarMotion_Init(PlanarMotion_t *state,float dt,float Delta_X,float Delta_Y,float Delta_Z,float Delta_AX,float Delta_AY,float Delta_VX,float Delta_VY,float Delta_WZ,float Delta_GZ)
{
    float Delta_Q[3];
    Delta_Q[0]=Delta_X;
    Delta_Q[1]=Delta_Y;
    Delta_Q[2]=Delta_Z;
    float Delta_R[3];
    Delta_R[0]=Delta_AX;
    Delta_R[1]=Delta_AY;
    Delta_R[2]=Delta_VX;
    Delta_R[3]=Delta_VY;
    Delta_R[4]=Delta_WZ;
    Delta_R[5]=Delta_GZ;
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    arm_mat_init_f32(&X, 8, 1, X_buf);
    arm_mat_init_f32(&A, 8, 8, A_buf);
    arm_mat_init_f32(&A_T, 8, 8, A_T_buf);
    arm_mat_init_f32(&AP, 8, 8, AP_buf);
    arm_mat_init_f32(&P, 8, 8, P_buf);
    arm_mat_init_f32(&APA_T, 8, 8, APA_T_buf);
    arm_mat_init_f32(&Q, 8, 8, Q_buf);
    arm_mat_init_f32(&H, 6, 8, H_buf);
    arm_mat_init_f32(&HP, 6, 8, HP_buf);
    arm_mat_init_f32(&H_T, 8, 6, H_T_buf);
    arm_mat_init_f32(&HPH_T, 6, 6, HPH_T_buf);
    arm_mat_init_f32(&S, 6, 6, S_buf);
    arm_mat_init_f32(&PH_T, 8, 6, PH_T_buf);
    arm_mat_init_f32(&R, 6, 6, R_buf);
    arm_mat_init_f32(&K, 8, 6, K_buf);
    arm_mat_init_f32(&HX, 6, 1, HX_buf);
    arm_mat_init_f32(&Z, 6, 1, Z_buf);
    arm_mat_init_f32(&Z_HX, 6, 1, Z_HX_buf);
    arm_mat_init_f32(&KZ_HX, 8, 1, KZ_HX_buf);
    arm_mat_init_f32(&I, 8, 8, I_buf);
    arm_mat_init_f32(&KH, 8, 8, KH_buf);
    arm_mat_init_f32(&I_KH, 8, 8, I_KH_buf);

    for(uint8_t i=0;i<64;i+=9)
    {
        I_buf[i]=1;
    }

    for(uint8_t i=0;i<2;i++)
    {
        A_buf[27*i]=1;
        A_buf[27*i+1]=dt;
        A_buf[27*i+2]=0.5f*dt*dt;
        A_buf[27*i+9]=1;
        A_buf[27*i+10]=dt;
        A_buf[27*i+18]=1;
    }

    A_buf[54]=1;
    A_buf[55]=dt;
    A_buf[63]=1;

    H_buf[2]=H_buf[13]=H_buf[17]=H_buf[28]=H_buf[39]=H_buf[47]=1;

    for(uint8_t i=0;i<2;i++)
    {
        Q_buf[27*i]=Delta_Q[i]*pow(dt,5)/20.0f;
        Q_buf[27*i+1]=Delta_Q[i]*pow(dt,4)/8.0f;
        Q_buf[27*i+2]=Delta_Q[i]*pow(dt,3)/6.0f;
        Q_buf[27*i+8]=Delta_Q[i]*pow(dt,4)/8.0f;
        Q_buf[27*i+9]=Delta_Q[i]*pow(dt,3)/3.0f;
        Q_buf[27*i+10]=Delta_Q[i]*pow(dt,2)/2.0f;
        Q_buf[27*i+16]=Delta_Q[i]*pow(dt,3)/6.0f;
        Q_buf[27*i+17]=Delta_Q[i]*pow(dt,2)/2.0f;
        Q_buf[27*i+18]=Delta_Q[i]*dt;
    }

    Q_buf[54]=Delta_Q[2]*pow(dt,3)/3.0f;
    Q_buf[55]=Delta_Q[2]*pow(dt,2)/2.0f;
    Q_buf[62]=Delta_Q[2]*pow(dt,2)/2.0f;
    Q_buf[63]=Delta_Q[2]*dt;

    for(uint8_t i=0;i<6;i++)
    {
        R_buf[7*i]=Delta_R[i];
    }
}

void PlanarMotion_Reset(PlanarMotion_t *state)
{
    memset(X_buf, 0, sizeof(X_buf));
    memset(state, 0, sizeof(PlanarMotion_t));
}

void PlanarMotion_Update(PlanarMotion_t *state,float ax_mes,float ay_mes,float vx_mes,float vy_mes,float wz_mes,float gz_mes)
{
    Z_buf[0]=ax_mes;
    Z_buf[1]=ay_mes;
    Z_buf[2]=vx_mes;
    Z_buf[3]=vy_mes;
    Z_buf[4]=wz_mes;
    Z_buf[5]=gz_mes;
    arm_status stat;
    stat = arm_mat_mult_f32(&A, &X, &X);

    stat = arm_mat_trans_f32(&A,&A_T);
    stat = arm_mat_mult_f32(&A, &P, &AP);
    stat = arm_mat_mult_f32(&AP, &A_T, &APA_T);
    stat = arm_mat_add_f32(&APA_T, &Q, &P);

    stat = arm_mat_mult_f32(&H, &P, &HP);
    stat = arm_mat_trans_f32(&H,&H_T);
    stat = arm_mat_mult_f32(&HP, &H_T, &HPH_T);
    stat = arm_mat_add_f32(&HPH_T, &R, &S);

    stat = arm_mat_mult_f32(&P, &H_T, &PH_T);
    stat = arm_mat_inverse_f32(&S,&S);
    stat = arm_mat_mult_f32(&PH_T, &S, &K);

    stat = arm_mat_mult_f32(&H, &X, &HX);
    stat = arm_mat_sub_f32(&Z, &HX, &Z_HX);
    stat = arm_mat_mult_f32(&K, &Z_HX, &KZ_HX);
    stat = arm_mat_add_f32(&X, &KZ_HX, &X);

    stat = arm_mat_mult_f32(&K, &H, &KH);
    stat = arm_mat_sub_f32(&I, &KH, &I_KH);
    stat = arm_mat_mult_f32(&I_KH, &P, &P);
    if (stat != ARM_MATH_SUCCESS) {
        // 维度错误 / 空指针
    }
    X_buf[6]=wrap_pi(X_buf[6]);
    state->x_m=X_buf[0];
    state->vx_mps=X_buf[1];
    state->ax_world_mps2=X_buf[2];
    state->y_m=X_buf[3];
    state->vy_mps=X_buf[4];
    state->ay_world_mps2=X_buf[5];
    state->yaw_rad=X_buf[6];
    state->wz_mps=X_buf[7];
}
