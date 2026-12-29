#ifndef BMI088_CONFIG_H
#define BMI088_CONFIG_H

#include <stdint.h>

/* Default is ON. Runtime switch: g_bmi088_heater_enable (0/1). */
#ifndef BMI088_HEATER_DEFAULT_ENABLE
#define BMI088_HEATER_DEFAULT_ENABLE 0
#endif

#define BMI088_HEATER_TARGET_C 50.0f
#define BMI088_HEATER_PREHEAT_COMPARE 1000U /* Nominal preheat at 25.2 V. */
#define BMI088_HEATER_MAX_COMPARE 10000U /* Donor limit after voltage compensation. */
#define BMI088_HEATER_NOMINAL_VOLTAGE 25.2f
#define BMI088_SUPPLY_ADC_REFERENCE_V 3.3f
#define BMI088_SUPPLY_DIVIDER_RATIO 11.0f
#define BMI088_CALIBRATION_MAX_DRIFT_DEG_MIN 0.1f

// Stationary gyro bias from bmi_COM67_20261222_213807.csv, 150-360 s at 50 C (CH18-20, unique CH1).
// Z scale retained from the previous HI12 rotation test (bmi数据19.csv).
#ifndef BMI088_USE_BOARD_GYRO_CALIBRATION
#define BMI088_USE_BOARD_GYRO_CALIBRATION 1
#endif

#ifndef BMI088_USE_ONLINE_ZUPT
#define BMI088_USE_ONLINE_ZUPT BMI088_USE_BOARD_GYRO_CALIBRATION
#endif

typedef enum {
    BMI088_CAL_IDLE = 0,
    BMI088_CAL_WAIT_TEMPERATURE = 1,
    BMI088_CAL_COLLECT = 2,
    BMI088_CAL_VALIDATE = 3,
    BMI088_CAL_SUCCESS = 4,
    BMI088_CAL_CANCELLED = 5,
    BMI088_CAL_MOTION_FAILED = 6,
    BMI088_CAL_TEMPERATURE_FAILED = 7,
    BMI088_CAL_DATA_FAILED = 8,
    BMI088_CAL_DRIFT_FAILED = 9
} BMI088_CalibrationStatus;

#ifdef __cplusplus
#if BMI088_USE_BOARD_GYRO_CALIBRATION
namespace BMI088_Calibration
{
// Corrected gyro: corrected = (measured - Gyro_Bias) * Gyro_Scale.
static const float Gyro_Bias[3] = {
    0.00372117f,
    -0.00159816f,
    0.00385060f
};
static const float Gyro_Scale[3] = {
    1.0f,
    1.0f,
    0.98615f
};
}
#endif

/* Owned by the IMU task/platform adapter. Initialization uses bounded blocking IO. */
bool BMI088_IO_Read(bool accel, uint8_t address, uint8_t *data, uint16_t length);
bool BMI088_IO_Write(bool accel, uint8_t address, uint8_t value);
void BMI088_IO_DelayMs(uint32_t milliseconds);
void BMI088_IO_SetHeaterDuty(uint16_t compare);
bool BMI088_IO_GetSupplyVoltage(float *voltage_v);

// Task context: calibration/start and bounded stale/error recovery.
bool BMI088_Voltage_Start();
void BMI088_Voltage_Poll();
// Coherent snapshot. Returns false until the first valid sample or after 250 ms.
bool BMI088_Voltage_Read(float *voltage_v, uint16_t *adc_raw);
#endif

#endif
