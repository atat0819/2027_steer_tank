#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "../RtosTask/imu_task.hpp"
#include "../RtosTask/bmi088_usb.h"

static BMI088_State input;
static float packet[34];
float HI12_USB_GetYawDeg(void) { return -123.456f; }
void HI12_USB_GetSnapshot(HI12_USB_Snapshot *snapshot)
{
    assert(snapshot != NULL);
    snapshot->yaw_deg = -123.456f;
    snapshot->pitch_deg = 12.345f;
    snapshot->roll_deg = -6.789f;
    snapshot->gyro_z_deg_s = 45.678f;
}
static unsigned snapshots;
static unsigned sends;

uint8_t BMI088_GetState(BMI088_State *state)
{
    ++snapshots;
    *state = input;
    return input.online;
}

void vofa_sendN(const float *data, uint8_t count)
{
    assert(count == 34);
    memcpy(packet, data, sizeof(packet));
    ++sends;
}

static void near_value(unsigned channel, float value, float tolerance)
{
    assert(fabsf(packet[channel] - value) <= tolerance);
}

int main(void)
{
    /* An offline sensor must still report diagnostic/voltage state. */
    input.supply_voltage_v = 24.5f;
    input.voltage_valid = 1;
    input.init_failures = 2;
    BMI088_USB_Send();
    assert(snapshots == 1 && sends == 1);
    near_value(10, 24.5f, 0);
    near_value(11, 0, 0);
    near_value(18, 1, 0);
    near_value(25, 2, 0);

    input.euler_rad[0] = 1.5707963267948966f;
    input.euler_rad[1] = -0.5235987755982988f;
    input.euler_rad[2] = 3.1415926535897932f;
    input.gyro_rad_s[0] = -3.1415926535897932f;
    input.gyro_rad_s[1] = 0.17453292519943295f;
    input.gyro_rad_s[2] = 0;
    input.accel_mps2[0] = -1.25f;
    input.accel_mps2[1] = 2.5f;
    input.accel_mps2[2] = 9.81f;
    input.temperature_c = 49.75f;
    input.online = 1;
    /* Exceeds the 32-bit microsecond counter range; do not truncate. */
    input.gyro_timestamp_us = UINT64_C(5000000123);
    input.accel_timestamp_us = UINT64_C(4999999500);
    input.quaternion[0] = 0.5f;
    input.quaternion[1] = -0.5f;
    input.quaternion[2] = 0.5f;
    input.quaternion[3] = -0.5f;
    input.heater_enabled = 1;
    input.gyro_samples = 10000;
    input.accel_samples = 8000;
    input.transfer_errors = 3;
    input.sample_overruns = 4;
    input.stale_samples = 5;
    input.calculating_time_us = 127;
    input.calibration_state = BMI088_CAL_VALIDATE;
    input.calibration_progress = 75;
    input.calibration_drift_deg_min = 0.08f;
    BMI088_USB_Send();
    assert(snapshots == 2 && sends == 2);
    near_value(0, 90, 0.0001f);
    near_value(1, -30, 0.0001f);
    near_value(2, 180, 0.0001f);
    near_value(3, -180, 0.0001f);
    near_value(4, 10, 0.0001f);
    near_value(5, 0, 0);
    near_value(6, -1.25f, 0);
    near_value(7, 2.5f, 0);
    near_value(8, 9.81f, 0);
    near_value(9, 49.75f, 0);
    near_value(10, 24.5f, 0);
    near_value(11, 1, 0);
    near_value(12, 5000.000123f, 0.001f);
    near_value(13, 4999.9995f, 0.001f);
    near_value(14, 0.5f, 0);
    near_value(15, -0.5f, 0);
    near_value(16, 0.5f, 0);
    near_value(17, -0.5f, 0);
    near_value(18, 1, 0);
    near_value(19, 1, 0);
    near_value(20, 10000, 0);
    near_value(21, 8000, 0);
    near_value(22, 3, 0);
    near_value(23, 4, 0);
    near_value(24, 5, 0);
    near_value(25, 2, 0);
    near_value(26, 127, 0);
    near_value(27, BMI088_CAL_VALIDATE, 0);
    near_value(28, 75, 0);
    near_value(29, 0.08f, 0);
    near_value(30, -123.456f, 0);
    near_value(31, 12.345f, 0);
    near_value(32, -6.789f, 0);
    near_value(33, 45.678f, 0);
    return 0;
}
