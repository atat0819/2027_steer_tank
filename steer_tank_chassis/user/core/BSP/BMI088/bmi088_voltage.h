#ifndef BMI088_VOLTAGE_H
#define BMI088_VOLTAGE_H

#include <stdint.h>

// Task context: calibration/start and bounded stale/error recovery.
bool BMI088_Voltage_Start();
void BMI088_Voltage_Poll();
// Coherent snapshot. Returns false until the first valid sample or after 250 ms.
bool BMI088_Voltage_Read(float *voltage_v, uint16_t *adc_raw);

#endif
