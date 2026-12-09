#ifndef BMI088_IO_H
#define BMI088_IO_H

#include <stdint.h>

/* Owned by the IMU task/platform adapter. Initialization uses bounded blocking IO. */
bool BMI088_IO_Read(bool accel, uint8_t address, uint8_t *data, uint16_t length);
bool BMI088_IO_Write(bool accel, uint8_t address, uint8_t value);
void BMI088_IO_DelayMs(uint32_t milliseconds);
void BMI088_IO_SetHeaterDuty(uint16_t compare);
bool BMI088_IO_GetSupplyVoltage(float *voltage_v);

#endif
