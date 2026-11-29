#include "IMU.h"
#include "math.h"
#include "string.h"

static float wrap_pi(float ang)
{
    while(ang >  M_PI) ang -= 2.0f * M_PI;
    while(ang < -M_PI) ang += 2.0f * M_PI;
    return ang;
}

static void mat_eye2(float m[2][2])
{
    m[0][0]=1;m[0][1]=0;
    m[1][0]=0;m[1][1]=1;
}

static void mat_mul22(const float A[2][2], const float B[2][2], float C[2][2])
{
    float t[2][2]={0};
    t[0][0]=A[0][0]*B[0][0]+A[0][1]*B[1][0];
    t[0][1]=A[0][0]*B[0][1]+A[0][1]*B[1][1];
    t[1][0]=A[1][0]*B[0][0]+A[1][1]*B[1][0];
    t[1][1]=A[1][0]*B[0][1]+A[1][1]*B[1][1];
    memcpy(C,t,sizeof(t));
}

static void mat_mul21(const float A[2][2], const float B[2], float C[2])
{
    float t[2]={0};
    t[0]=A[0][0]*B[0]+A[0][1]*B[1];
    t[1]=A[1][0]*B[0]+A[1][1]*B[1];
    memcpy(C,t,sizeof(t));
}

static void mat_mul12(const float A[2], const float B[2][2], float C[2])
{
    float t[2]={0};
    t[0]=A[0]*B[0][0]+A[1]*B[1][0];
    t[1]=A[0]*B[0][1]+A[1]*B[1][1];
    memcpy(C,t,sizeof(t));
}

static void mat_add22(const float A[2][2], const float B[2][2], float C[2][2])
{
    for(int i=0;i<2;i++)
        for(int j=0;j<2;j++)
            C[i][j]=A[i][j]+B[i][j];
}

void YawKF2_Init(YawKF2_t *kf, float dt, float Q_yaw, float Q_bias, float R_yaw)
{
    memset(kf,0,sizeof(YawKF2_t));
    kf->dt = dt;
    kf->R = R_yaw;

    kf->Q[0][0] = Q_yaw;
    kf->Q[1][1] = Q_bias;

    mat_eye2(kf->P);
    kf->P[0][0] = 0.1f;
    kf->P[1][1] = 0.001f;
}

static void YawKF2_Predict(YawKF2_t *kf, float wz)
{
    float dt = kf->dt;
    float *X = kf->X;
    float yaw = X[0];
    float bias = X[1];

    // 状态预测
    X[0] = wrap_pi(yaw + (wz - bias)*dt);
    X[1] = bias;

    // F
    float F[2][2] = {
        {1, -dt},
        {0, 1}
    };
    float Ft[2][2] = {
        {1, 0},
        {-dt,1}
    };
    float FP[2][2], FPFt[2][2];
    mat_mul22(F, kf->P, FP);
    mat_mul22(FP, Ft, FPFt);
    mat_add22(FPFt, kf->Q, kf->P);
}

static void YawKF2_Update(YawKF2_t *kf, float yaw_obs)
{
    float *X = kf->X;
    float err = wrap_pi(yaw_obs - X[0]);

    float H[2] = {1,0};
    float HP[2];
    HP[0] = H[0]*kf->P[0][0] + H[1]*kf->P[1][0];
    HP[1] = H[0]*kf->P[0][1] + H[1]*kf->P[1][1];

    float S = HP[0] * H[0] + HP[1] * H[1] + kf->R;
    float invS = 1.0f / S;

    float K[2];
    K[0] = HP[0] * invS;
    K[1] = HP[1] * invS;

    // 修正状态
    X[0] = wrap_pi(X[0] + K[0] * err);
    X[1] = X[1] + K[1] * err;

    // P = (I-KH)P
    float KH[2][2];
    KH[0][0]=K[0]*H[0]; KH[0][1]=K[0]*H[1];
    KH[1][0]=K[1]*H[0]; KH[1][1]=K[1]*H[1];
    float I_KH[2][2];
    mat_eye2(I_KH);
    I_KH[0][0]-=KH[0][0]; I_KH[0][1]-=KH[0][1];
    I_KH[1][0]-=KH[1][0]; I_KH[1][1]-=KH[1][1];

    float tmp[2][2];
    mat_mul22(I_KH, kf->P, tmp);
    memcpy(kf->P, tmp, sizeof(tmp));
}

/**
 * @param z[0] wz rad/s
 * @param z[1] yaw_obs rad
 * @param obs_valid 1有观测，0只预测
 */
void YawKF2_Run(YawKF2_t *kf, float z[2], uint8_t obs_valid)
{
    YawKF2_Predict(kf, z[0]);
    if(obs_valid)
    {
        YawKF2_Update(kf, z[1]);
    }
}

#define PLANAR_PI               3.14159265358979323846f
#define PLANAR_HALF_PI          1.57079632679489661923f
#define PLANAR_DEG2RAD          (PLANAR_PI / 180.0f)
#define PLANAR_G                9.80665f

#define PLANAR_TILT_ALPHA       0.98f
#define PLANAR_ACC_DEADBAND     0.03f
#define PLANAR_STILL_ACC        0.20f
#define PLANAR_STILL_GYRO       0.05f
#define PLANAR_ZUPT_SAMPLES     20U
#define PLANAR_BIAS_ALPHA       0.01f
#define PLANAR_BIAS_LIMIT       0.50f
#define PLANAR_MAX_SPEED        5.0f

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

void PlanarMotion_Init(PlanarMotion_t *state)
{
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
}

void PlanarMotion_Reset(PlanarMotion_t *state, float yaw_rad)
{
    if (state == NULL) {
        return;
    }

    PlanarMotion_Init(state);
    state->yaw_rad = wrap_pi(yaw_rad);
}

void PlanarMotion_Update(PlanarMotion_t *state,
                         float ax_mps2,
                         float ay_mps2,
                         float az_mps2,
                         float gx_dps,
                         float gy_dps,
                         float gz_dps,
                         float dt_s)
{
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;

    float accel_norm;
    float gravity_x;
    float gravity_y;
    float linear_x;
    float linear_y;
    float linear_norm;
    float yaw_rate;

    float cos_yaw;
    float sin_yaw;
    float ax_world;
    float ay_world;
    float ax_mid;
    float ay_mid;
    float new_vx;
    float new_vy;

    if ((state == NULL) || (dt_s <= 0.0f) || (dt_s > 0.10f)) {
        return;
    }

    ax = PLANAR_IMU_X_SIGN * ax_mps2;
    ay = PLANAR_IMU_Y_SIGN * ay_mps2;
    az = PLANAR_IMU_Z_SIGN * az_mps2;

    gx = PLANAR_IMU_GYRO_X_SIGN * gx_dps * PLANAR_DEG2RAD;
    gy = PLANAR_IMU_GYRO_Y_SIGN * gy_dps * PLANAR_DEG2RAD;
    gz = PLANAR_IMU_GYRO_Z_SIGN * gz_dps * PLANAR_DEG2RAD;

    /* 用加速度计修正 roll/pitch，用陀螺仪提供短时动态响应。 */
    accel_norm = sqrtf(ax * ax + ay * ay + az * az);

    if ((accel_norm > (0.5f * PLANAR_G)) &&
        (accel_norm < (1.5f * PLANAR_G)))
    {
        float roll_acc = atan2f(ay, az);
        float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az));

        if (state->attitude_valid == 0U) {
            state->roll_rad = roll_acc;
            state->pitch_rad = pitch_acc;
            state->attitude_valid = 1U;
        } else {
            float roll_predict = state->roll_rad + gx * dt_s;
            float pitch_predict = state->pitch_rad + gy * dt_s;

            state->roll_rad =
                PLANAR_TILT_ALPHA * roll_predict +
                (1.0f - PLANAR_TILT_ALPHA) * roll_acc;

            state->pitch_rad =
                PLANAR_TILT_ALPHA * pitch_predict +
                (1.0f - PLANAR_TILT_ALPHA) * pitch_acc;

            state->roll_rad = wrap_pi(state->roll_rad);
            state->pitch_rad =
                planar_clamp(state->pitch_rad, PLANAR_HALF_PI);
        }
    }

    /* 静止时加速度计测量到的是重力反作用力，这里计算车体系重力分量。 */
    gravity_x = -PLANAR_G * sinf(state->pitch_rad);
    gravity_y =  PLANAR_G * sinf(state->roll_rad) *
                 cosf(state->pitch_rad);

    linear_x = ax - gravity_x - state->accel_bias_x_mps2;
    linear_y = ay - gravity_y - state->accel_bias_y_mps2;

    yaw_rate = gz - state->gyro_bias_z_rad_s;
    linear_norm = sqrtf(linear_x * linear_x + linear_y * linear_y);

    /* 连续低加速度、低角速度后进入静止状态。 */
    if ((state->attitude_valid != 0U) &&
        (linear_norm < PLANAR_STILL_ACC) &&
        (fabsf(yaw_rate) < PLANAR_STILL_GYRO))
    {
        if (state->still_samples < PLANAR_ZUPT_SAMPLES) {
            state->still_samples++;
        }
    } else {
        state->still_samples = 0U;
    }

    state->stationary =
        (state->still_samples >= PLANAR_ZUPT_SAMPLES) ? 1U : 0U;

    if (state->stationary != 0U) {
        /* 静止时持续学习传感器残余零偏，并执行零速修正。 */
        state->accel_bias_x_mps2 += PLANAR_BIAS_ALPHA * linear_x;
        state->accel_bias_y_mps2 += PLANAR_BIAS_ALPHA * linear_y;
        state->gyro_bias_z_rad_s += PLANAR_BIAS_ALPHA * yaw_rate;

        state->accel_bias_x_mps2 =
            planar_clamp(state->accel_bias_x_mps2, PLANAR_BIAS_LIMIT);
        state->accel_bias_y_mps2 =
            planar_clamp(state->accel_bias_y_mps2, PLANAR_BIAS_LIMIT);
        state->gyro_bias_z_rad_s =
            planar_clamp(state->gyro_bias_z_rad_s, PLANAR_BIAS_LIMIT);

        linear_x = 0.0f;
        linear_y = 0.0f;
        state->vx_mps = 0.0f;
        state->vy_mps = 0.0f;
    }

    if (fabsf(linear_x) < PLANAR_ACC_DEADBAND) {
        linear_x = 0.0f;
    }
    if (fabsf(linear_y) < PLANAR_ACC_DEADBAND) {
        linear_y = 0.0f;
    }

    if (state->stationary != 0U) {
        yaw_rate = 0.0f;
        state->last_yaw_rate_rad_s = 0.0f;
    } else {
        yaw_rate = gz - state->gyro_bias_z_rad_s;
    }

    /* 梯形积分计算 Yaw。 */
    state->yaw_rad = wrap_pi(
        state->yaw_rad +
        0.5f * (state->last_yaw_rate_rad_s + yaw_rate) * dt_s);

    state->last_yaw_rate_rad_s = yaw_rate;

    /* 车体加速度旋转到世界坐标系。 */
    cos_yaw = cosf(state->yaw_rad);
    sin_yaw = sinf(state->yaw_rad);

    ax_world = cos_yaw * linear_x - sin_yaw * linear_y;
    ay_world = sin_yaw * linear_x + cos_yaw * linear_y;

    if (state->stationary != 0U) {
        ax_world = 0.0f;
        ay_world = 0.0f;
    }

    state->ax_world_mps2 = ax_world;
    state->ay_world_mps2 = ay_world;

    if (state->stationary == 0U) {
        ax_mid = 0.5f *
                 (state->last_ax_world_mps2 + ax_world);
        ay_mid = 0.5f *
                 (state->last_ay_world_mps2 + ay_world);

        new_vx = state->vx_mps + ax_mid * dt_s;
        new_vy = state->vy_mps + ay_mid * dt_s;

        new_vx = planar_clamp(new_vx, PLANAR_MAX_SPEED);
        new_vy = planar_clamp(new_vy, PLANAR_MAX_SPEED);

        state->x_m += 0.5f * (state->vx_mps + new_vx) * dt_s;
        state->y_m += 0.5f * (state->vy_mps + new_vy) * dt_s;

        state->vx_mps = new_vx;
        state->vy_mps = new_vy;
    }

    state->last_ax_world_mps2 = ax_world;
    state->last_ay_world_mps2 = ay_world;
}
