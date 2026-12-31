/**
 * @file kalman.c
 * @brief 一维卡尔曼滤波 + 二阶角度卡尔曼滤波（加速度计 + 陀螺仪）
 */

#include "kalman.h"

/* ======================== 一维卡尔曼 ======================== */

void Kalman1D_Init(Kalman1D_t *kf, float q, float r, float initial_value)
{
    if (kf == NULL) return;
    kf->q = q;
    kf->r = r;
    kf->x = initial_value;
    kf->p = 1.0f;
    kf->k = 0.0f;
}

float Kalman1D_Update(Kalman1D_t *kf, float measurement)
{
    if (kf == NULL) return 0.0f;

    /* 预测：随机游走模型 */
    kf->p += kf->q;

    /* 更新：K = P / (P + R) */
    kf->k = kf->p / (kf->p + kf->r);
    kf->x += kf->k * (measurement - kf->x);
    kf->p = (1.0f - kf->k) * kf->p;

    return kf->x;
}

/* ==================== 角度卡尔曼（2 状态） ==================== */

void KalmanAngle_Init(KalmanAngle_t *kf, float q_angle, float q_bias, float r_measure)
{
    if (kf == NULL) return;
    kf->angle = 0.0f;
    kf->gyro_bias = 0.0f;

    kf->p[0][0] = 1.0f;
    kf->p[0][1] = 0.0f;
    kf->p[1][0] = 0.0f;
    kf->p[1][1] = 1.0f;

    kf->q_angle = q_angle;
    kf->q_bias = q_bias;
    kf->r_measure = r_measure;
}

/**
 * @brief 角度卡尔曼更新
 * @param kf         滤波器
 * @param acc_angle  加速度计解算角度（deg）
 * @param gyro_rate  陀螺仪角速度（deg/s）
 * @param dt         采样周期（s）
 * @return 融合后的角度（deg）
 *
 * 状态：x = [angle, gyro_bias]^T；测量：z = acc_angle
 * 注意：gyro_rate 与 acc_angle 的符号方向必须一致，否则滤波器会发散。
 */
float KalmanAngle_Update(KalmanAngle_t *kf, float acc_angle, float gyro_rate, float dt)
{
    float y;
    float s;
    float k0;
    float k1;
    float p00_temp;
    float p01_temp;

    if (kf == NULL) return 0.0f;

    /* 1. 预测状态 */
    kf->angle += (gyro_rate - kf->gyro_bias) * dt;

    /* 2. 预测误差协方差：P = A P A^T + Q */
    kf->p[0][0] += dt * (dt * kf->p[1][1] - kf->p[0][1] - kf->p[1][0] + kf->q_angle);
    kf->p[0][1] -= dt * kf->p[1][1];
    kf->p[1][0] -= dt * kf->p[1][1];
    kf->p[1][1] += kf->q_bias * dt;

    /* 3. 新息与卡尔曼增益 */
    y = acc_angle - kf->angle;
    s = kf->p[0][0] + kf->r_measure;
    k0 = kf->p[0][0] / s;
    k1 = kf->p[1][0] / s;

    /* 4. 状态更新 */
    kf->angle += k0 * y;
    kf->gyro_bias += k1 * y;

    /* 5. 协方差更新：P = (I - K H) P，先保存旧值 */
    p00_temp = kf->p[0][0];
    p01_temp = kf->p[0][1];
    kf->p[0][0] -= k0 * p00_temp;
    kf->p[0][1] -= k0 * p01_temp;
    kf->p[1][0] -= k1 * p00_temp;
    kf->p[1][1] -= k1 * p01_temp;

    return kf->angle;
}
