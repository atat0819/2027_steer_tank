#include "bmi088_usb.h"
#include "imu_task.hpp"
#include "can_send_task.hpp"

void BMI088_USB_Send(void)
{
    BMI088_State state;
    HI12_USB_Snapshot hi12 = {0};
    BMI088_GetState(&state);
    HI12_USB_GetSnapshot(&hi12);
    const float rad_to_deg = 57.29577951308232f;
    /* Fixed channel order is documented in docs/bmi088_usb.md. */
    const float channels[34] = {
        state.euler_rad[0] * rad_to_deg, /* Yaw, Pitch, Roll (deg). */
        state.euler_rad[1] * rad_to_deg,
        state.euler_rad[2] * rad_to_deg,
        state.gyro_rad_s[0] * rad_to_deg, /* X, Y, Z (deg/s). */
        state.gyro_rad_s[1] * rad_to_deg,
        state.gyro_rad_s[2] * rad_to_deg,
        state.accel_mps2[0],            /* X, Y, Z (m/s^2), including gravity. */
        state.accel_mps2[1],
        state.accel_mps2[2],
        state.temperature_c,
        state.supply_voltage_v,
        (float)state.online,
        (float)state.gyro_timestamp_us * 1.0e-6f,
        (float)state.accel_timestamp_us * 1.0e-6f,
        state.quaternion[0],            /* w, x, y, z. */
        state.quaternion[1],
        state.quaternion[2],
        state.quaternion[3],
        (float)state.voltage_valid,
        (float)state.heater_enabled,
        (float)state.gyro_samples,
        (float)state.accel_samples,
        (float)state.transfer_errors,
        (float)state.sample_overruns,
        (float)state.stale_samples,
        (float)state.init_failures,
        (float)state.calculating_time_us,
        (float)state.calibration_state,
        (float)state.calibration_progress,
        state.calibration_drift_deg_min,
        hi12.yaw_deg,
        hi12.pitch_deg,
        hi12.roll_deg,
        hi12.gyro_z_deg_s
    };
    vofa_sendN(channels, 34);
}
