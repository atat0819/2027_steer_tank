#ifndef BMI088_USB_H
#define BMI088_USB_H

#ifdef __cplusplus
extern "C" {
#endif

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
