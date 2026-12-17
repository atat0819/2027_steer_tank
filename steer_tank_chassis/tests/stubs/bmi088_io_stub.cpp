#include "BSP/BMI088/bmi088_config.h"

bool BMI088_IO_Read(bool, uint8_t, uint8_t *, uint16_t) { return false; }
bool BMI088_IO_Write(bool, uint8_t, uint8_t) { return false; }
void BMI088_IO_DelayMs(uint32_t) {}
void BMI088_IO_SetHeaterDuty(uint16_t) {}
bool BMI088_IO_GetSupplyVoltage(float *) { return false; }
