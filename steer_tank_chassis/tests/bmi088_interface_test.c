#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "../user/core/BSP/BMI088/bmi088_interface.h"

static BMI088_State mock_state;

uint8_t BMI088_GetState(BMI088_State *state)
{
    if (state == NULL) return 0U;
    *state = mock_state;
    return mock_state.online;
}

static void nearf(float actual, float expected, float tol)
{
    assert(fabsf(actual - expected) <= tol);
}

int main(void)
{
    BMI088_Data d;
    float q4[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    memset(&mock_state, 0, sizeof(mock_state));
    mock_state.temperature_c = 49.5f;
    assert(BMI088_IsOnline() == 0U);
    assert(BMI088_GetData(NULL) == 0U);
    assert(BMI088_GetQuaternion(NULL) == 0U);
    assert(BMI088_GetData(&d) == 0U);
    nearf(BMI088_GetTemperatureC(), 49.5f, 1e-6f);
    assert(BMI088_GetGyroRadS(3U) == 0.0f);
    assert(BMI088_GetAngAccRadS2(3U) == 0.0f);
    assert(BMI088_GetAccMps2(3U) == 0.0f);

    mock_state.online = 1U;
    mock_state.temperature_c = 50.125f;
    mock_state.euler_rad[0] = 1.5707963267948966f;
    mock_state.euler_rad[1] = -0.5235987755982988f;
    mock_state.euler_rad[2] = 0.7853981633974483f;
    mock_state.add_yaw_rad = 7.853981633974483f;

    mock_state.gyro_rad_s[2] = 99.0f; /* Uncalibrated raw must not be returned by interface getters. */
    mock_state.gyro_cal_rad_s[0] = 0.5f;
    mock_state.gyro_cal_rad_s[1] = -1.25f;
    mock_state.gyro_cal_rad_s[2] = 3.1415926535897932f;
    mock_state.angular_accel_rad_s2[0] = -2.0f;
    mock_state.angular_accel_rad_s2[1] = 0.75f;
    mock_state.angular_accel_rad_s2[2] = 1.5f;
    mock_state.accel_mps2[0] = 1.96133f;
    mock_state.accel_mps2[1] = -0.980665f;
    mock_state.accel_mps2[2] = 9.80665f;
    mock_state.quaternion[0] = 0.70710678f;
    mock_state.quaternion[2] = -0.70710678f;

    assert(BMI088_IsOnline() == 1U);
    assert(BMI088_GetData(&d) == 1U);
    nearf(d.temperature_c, 50.125f, 1e-6f);
    nearf(BMI088_GetYawRad(), mock_state.euler_rad[0], 1e-6f);
    nearf(BMI088_GetPitchRad(), mock_state.euler_rad[1], 1e-6f);
    nearf(BMI088_GetRollRad(), mock_state.euler_rad[2], 1e-6f);
    nearf(BMI088_GetAddYawRad(), mock_state.add_yaw_rad, 1e-6f);
    nearf(BMI088_GetYawDeg(), 90.0f, 1e-4f);
    nearf(BMI088_GetPitchDeg(), -30.0f, 1e-4f);
    nearf(BMI088_GetRollDeg(), 45.0f, 1e-4f);
    nearf(BMI088_GetAddYawDeg(), 450.0f, 1e-4f);
    nearf(d.add_yaw_deg, 450.0f, 1e-4f);

    nearf(BMI088_GetGyroRadS(2U), mock_state.gyro_cal_rad_s[2], 1e-6f);
    nearf(BMI088_GetGyroDegS(2U), 180.0f, 1e-4f);
    nearf(d.gyro_deg_s[2], 180.0f, 1e-4f);
    nearf(BMI088_GetAngAccRadS2(0U), -2.0f, 1e-6f);
    nearf(BMI088_GetAngAccRadS2(2U), 1.5f, 1e-6f);
    nearf(BMI088_GetAngAccDegS2(2U), 1.5f * BMI088_RAD_TO_DEG, 1e-4f);
    nearf(d.ang_acc_deg_s2[2], 1.5f * BMI088_RAD_TO_DEG, 1e-4f);
    nearf(BMI088_GetAccMps2(2U), 9.80665f, 1e-6f);
    nearf(BMI088_GetAccG(0U), 0.2f, 1e-5f);
    nearf(BMI088_GetAccG(2U), 1.0f, 1e-5f);
    nearf(d.acc_g[1], -0.1f, 1e-5f);

    assert(BMI088_GetQuaternion(q4) == 1U);
    nearf(q4[0], 0.70710678f, 1e-6f);
    nearf(q4[2], -0.70710678f, 1e-6f);
    return 0;
}
