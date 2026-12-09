/** BMI088 register driver adapted from USTC-RoboWalker, yssickjgd, 2025. */
#include "bsp_bmi088_accel.h"
#include "../bmi088_io.h"
#include "../bmi088_config.h"
#include <stddef.h>
#include <string.h>
#include <math.h>

const float GRAVITY_ACCELERATION = 9.80665f;

bool Class_BMI088_Accel::Init(bool heater_enable)
{
    Valid_Flag = false;
    Temperature_Valid = false;
    Set_Heater_Enable(false);
    uint8_t id = 0;
    for (unsigned attempt = 0; attempt < 5 && id != 0x1e; ++attempt)
    {
        BMI088_IO_Read(true, offsetof(Struct_BMI088_Accel_Register, ACC_CHIP_ID_RO), &id, 1);
        BMI088_IO_DelayMs(5);
    }
    if (id != 0x1e || !BMI088_IO_Write(true, offsetof(Struct_BMI088_Accel_Register, ACC_SOFTRESET_WO), 0xb6)) return false;
    BMI088_IO_DelayMs(100);
    // The first access after reset selects SPI mode; the second reads the ID.
    BMI088_IO_Read(true, 0, &id, 1);
    if (!BMI088_IO_Read(true, 0, &id, 1) || id != 0x1e) return false;

    const uint8_t config[][2] = {
        {offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CTRL_RW), 0x04},
        {offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CONF_RW), 0x00},
        {offsetof(Struct_BMI088_Accel_Register, ACC_CONF_RW), 0xac}, // 1600 Hz.
        {offsetof(Struct_BMI088_Accel_Register, ACC_RANGE_RW), 0x03}, // +/-24g.
        {offsetof(Struct_BMI088_Accel_Register, INT1_IO_CTRL_RW), 0x08},
        {offsetof(Struct_BMI088_Accel_Register, INT_MAP_DATA_RW), 0x04},
    };
    for (unsigned i = 0; i < sizeof(config) / sizeof(config[0]); ++i)
    {
        bool verified = false;
        for (unsigned attempt = 0; attempt < 3 && !verified; ++attempt)
        {
            if (!BMI088_IO_Write(true, config[i][0], config[i][1])) continue;
            BMI088_IO_DelayMs(2);
            uint8_t actual = 0xff;
            verified = BMI088_IO_Read(true, config[i][0], &actual, 1) && actual == config[i][1];
        }
        if (!verified) return false;
    }
    PID_Temperature.Init(100.0f, 10.0f, 0.0f, 0.0f, 300.0f, 500.0f, 0.128f);
    Set_Heater_Enable(heater_enable);
    return true;
}

void Class_BMI088_Accel::Decode_Accel(const uint8_t data[6])
{
    memcpy(&Register.ACC_X_RO, data, 6);
    const float scale = 24.0f * GRAVITY_ACCELERATION / 32768.0f;
    Vector_Raw_Accel[0][0] = Register.ACC_X_RO * scale;
    Vector_Raw_Accel[1][0] = Register.ACC_Y_RO * scale;
    Vector_Raw_Accel[2][0] = Register.ACC_Z_RO * scale;
    Valid_Flag = true; // Finite int16 input and constant scaling.
}

void Class_BMI088_Accel::Decode_Temperature(const uint8_t data[2])
{
    int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 3) | (data[1] >> 5));
    if (raw & 0x0400) raw -= 2048;
    Now_Temperature = 23.0f + raw * 0.125f;
    Temperature_Valid = isfinite(Now_Temperature) && Now_Temperature >= -40.0f && Now_Temperature <= 85.0f;
}

void Class_BMI088_Accel::Set_Heater_Enable(bool enabled)
{
    Heater_Enable = enabled;
    if (!enabled)
    {
        PID_Temperature.Set_Integral_Error(0.0f);
        BMI088_IO_SetHeaterDuty(0);
    }
}

void Class_BMI088_Accel::Update_Heater(bool temperature_fresh)
{
    float voltage = 0.0f;
    if (!Heater_Enable || !temperature_fresh || !Temperature_Valid || Now_Temperature >= 60.0f ||
        !BMI088_IO_GetSupplyVoltage(&voltage) || !isfinite(voltage) || voltage < 1.0f)
    {
        PID_Temperature.Set_Integral_Error(0.0f);
        BMI088_IO_SetHeaterDuty(0);
        return;
    }
    float output = BMI088_HEATER_PREHEAT_COMPARE;
    if (Now_Temperature >= 45.0f)
    {
        PID_Temperature.Set_Now(Now_Temperature);
        PID_Temperature.Set_Target(BMI088_HEATER_TARGET_C);
        PID_Temperature.TIM_Calculate_PeriodElapsedCallback();
        output = PID_Temperature.Get_Out();
    }
    output = output / (voltage * voltage) * BMI088_HEATER_NOMINAL_VOLTAGE * BMI088_HEATER_NOMINAL_VOLTAGE;
    if (!isfinite(output) || output < 0.0f) output = 0.0f;
    if (output > BMI088_HEATER_MAX_COMPARE) output = BMI088_HEATER_MAX_COMPARE;
    BMI088_IO_SetHeaterDuty(static_cast<uint16_t>(output));
}
