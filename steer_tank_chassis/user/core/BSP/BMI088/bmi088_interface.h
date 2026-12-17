/**
 * @file bmi088_interface.h
 * @brief BMI088 外部线程安全读取接口 (C11 / C++11+ 通用，限 FreeRTOS 任务上下文调用)。
 *        坐标系 FLU: Yaw=Z, Pitch=Y, Roll=X; axis: 0=X, 1=Y, 2=Z。
 */
#ifndef BMI088_INTERFACE_H
#define BMI088_INTERFACE_H

#include <stddef.h>
#include <stdint.h>
#include "imu_task.hpp"

#define BMI088_RAD_TO_DEG 57.2957795130823208768f
#define BMI088_GRAVITY_MPS2 9.80665f

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float yaw_rad, pitch_rad, roll_rad, add_yaw_rad;
    float yaw_deg, pitch_deg, roll_deg, add_yaw_deg;
    float gyro_rad_s[3], gyro_deg_s[3];        /* 校准后角速度 [X, Y, Z]。 */
    float ang_acc_rad_s2[3], ang_acc_deg_s2[3];/* 25 Hz 滤波角加速度 [X, Y, Z]。 */
    float acc_mps2[3], acc_g[3];               /* 线加速度(含重力) [X, Y, Z]。 */
    float quaternion[4];                       /* [w, x, y, z]。 */
    float temperature_c;
    uint8_t online;
} BMI088_Data;

/* 控制环推荐：一次原子获取同一时刻对齐快照；返回 1=在线，0=离线或参数为 NULL。 */
static inline uint8_t BMI088_GetData(BMI088_Data *out)
{
    BMI088_State s;
    if (out == NULL) return 0U;
    BMI088_GetState(&s);
    out->yaw_rad = s.euler_rad[0];
    out->pitch_rad = s.euler_rad[1];
    out->roll_rad = s.euler_rad[2];
    out->add_yaw_rad = s.add_yaw_rad;
    out->yaw_deg = s.euler_rad[0] * BMI088_RAD_TO_DEG;
    out->pitch_deg = s.euler_rad[1] * BMI088_RAD_TO_DEG;
    out->roll_deg = s.euler_rad[2] * BMI088_RAD_TO_DEG;
    out->add_yaw_deg = s.add_yaw_rad * BMI088_RAD_TO_DEG;
    for (unsigned i = 0; i < 3; ++i)
    {
        out->gyro_rad_s[i] = s.gyro_cal_rad_s[i];
        out->gyro_deg_s[i] = s.gyro_cal_rad_s[i] * BMI088_RAD_TO_DEG;
        out->ang_acc_rad_s2[i] = s.angular_accel_rad_s2[i];
        out->ang_acc_deg_s2[i] = s.angular_accel_rad_s2[i] * BMI088_RAD_TO_DEG;
        out->acc_mps2[i] = s.accel_mps2[i];
        out->acc_g[i] = s.accel_mps2[i] / BMI088_GRAVITY_MPS2;
    }
    for (unsigned i = 0; i < 4; ++i) out->quaternion[i] = s.quaternion[i];
    out->temperature_c = s.temperature_c;
    out->online = s.online;
    return s.online;
}

static inline uint8_t BMI088_IsOnline(void)         { BMI088_State s; return BMI088_GetState(&s); }
static inline float   BMI088_GetTemperatureC(void)  { BMI088_State s; BMI088_GetState(&s); return s.temperature_c; }

static inline float BMI088_GetYawRad(void)          { BMI088_State s; BMI088_GetState(&s); return s.euler_rad[0]; }
static inline float BMI088_GetPitchRad(void)        { BMI088_State s; BMI088_GetState(&s); return s.euler_rad[1]; }
static inline float BMI088_GetRollRad(void)         { BMI088_State s; BMI088_GetState(&s); return s.euler_rad[2]; }
static inline float BMI088_GetAddYawRad(void)       { BMI088_State s; BMI088_GetState(&s); return s.add_yaw_rad; }

static inline float BMI088_GetYawDeg(void)          { return BMI088_GetYawRad() * BMI088_RAD_TO_DEG; }
static inline float BMI088_GetPitchDeg(void)        { return BMI088_GetPitchRad() * BMI088_RAD_TO_DEG; }
static inline float BMI088_GetRollDeg(void)         { return BMI088_GetRollRad() * BMI088_RAD_TO_DEG; }
static inline float BMI088_GetAddYawDeg(void)       { return BMI088_GetAddYawRad() * BMI088_RAD_TO_DEG; }

static inline float BMI088_GetGyroRadS(uint8_t axis)
{
    BMI088_State s;
    if (axis >= 3U) return 0.0f;
    BMI088_GetState(&s);
    return s.gyro_cal_rad_s[axis];
}

static inline float BMI088_GetGyroDegS(uint8_t axis)
{
    return BMI088_GetGyroRadS(axis) * BMI088_RAD_TO_DEG;
}

static inline float BMI088_GetAngAccRadS2(uint8_t axis)
{
    BMI088_State s;
    if (axis >= 3U) return 0.0f;
    BMI088_GetState(&s);
    return s.angular_accel_rad_s2[axis];
}

static inline float BMI088_GetAngAccDegS2(uint8_t axis)
{
    return BMI088_GetAngAccRadS2(axis) * BMI088_RAD_TO_DEG;
}

static inline float BMI088_GetAccMps2(uint8_t axis)
{
    BMI088_State s;
    if (axis >= 3U) return 0.0f;
    BMI088_GetState(&s);
    return s.accel_mps2[axis];
}

static inline float BMI088_GetAccG(uint8_t axis)
{
    return BMI088_GetAccMps2(axis) / BMI088_GRAVITY_MPS2;
}

static inline uint8_t BMI088_GetQuaternion(float out_wxyz[4])
{
    BMI088_State s;
    if (out_wxyz == NULL) return 0U;
    BMI088_GetState(&s);
    for (unsigned i = 0; i < 4; ++i) out_wxyz[i] = s.quaternion[i];
    return s.online;
}

#ifdef __cplusplus
}
#endif

#endif
