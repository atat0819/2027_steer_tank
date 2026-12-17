#ifndef ONBOARD_IMU_TASK_HPP
#define ONBOARD_IMU_TASK_HPP

#include <stdint.h>
#include "BSP/BMI088/bmi088_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint64_t gyro_timestamp_us;
    uint64_t accel_timestamp_us;
    float quaternion[4];
    float euler_rad[3]; /* Yaw, Pitch, Roll. */
    float gyro_rad_s[3];
    float accel_mps2[3];
    float temperature_c;
    float supply_voltage_v;
    uint16_t supply_adc_raw;
    uint8_t voltage_valid;
    uint32_t gyro_samples;
    uint32_t accel_samples;
    uint32_t transfer_errors;
    uint32_t sample_overruns;
    uint32_t stale_samples;
    uint32_t init_failures;
    uint32_t calculating_time_us;
    uint8_t initialized;
    uint8_t online;
    uint8_t heater_enabled;
    float gyro_bias_rad_s[3];
    float calibration_drift_deg_min;
    uint8_t calibration_state;
    uint8_t calibration_progress;
    float gyro_cal_rad_s[3];        /* Bias- & scale-compensated gyro [X, Y, Z] (rad/s). */
    float angular_accel_rad_s2[3];  /* 25 Hz LPF angular acceleration d(omega)/dt [X, Y, Z] (rad/s^2). */
    float add_yaw_rad;              /* Continuous multi-turn unwrapped Yaw (rad). */
} BMI088_State;

/* Configurable at runtime (0/1); initial value is in bmi088_config.h. */
extern volatile uint8_t g_bmi088_heater_enable;
/* USB C / X, or debugger: 1=start, 2=cancel. Consumed in the IMU task. */
extern volatile uint8_t g_bmi088_calibration_command;
extern volatile BMI088_State g_bmi088_state;
void imu_task(void *argument);
/* Task-context snapshot; returns whether both sensor streams are fresh. */
uint8_t BMI088_GetState(BMI088_State *state);

/* Task context only; 34-channel VOFA JustFloat, skips disconnected/busy USB. */
void BMI088_USB_Send(void);
/* Read-only HI12 Yaw in degrees; retains the last value if HI12 stops updating. */
float HI12_USB_GetYawDeg(void);

typedef struct
{
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    float gyro_z_deg_s;
} HI12_USB_Snapshot;

/* Read-only HI12 Euler angles (deg) and Z angular rate (deg/s); retains last values. */
void HI12_USB_GetSnapshot(HI12_USB_Snapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif
