/** BMI088 register driver adapted from USTC-RoboWalker, yssickjgd, 2025. */
#include "bsp_bmi088_gyro.h"
#include "../bmi088_io.h"
#include <stddef.h>
#include <string.h>

bool Class_BMI088_Gyro::Init()
{
    Valid_Flag = false;
    uint8_t id = 0;
    for (unsigned attempt = 0; attempt < 5 && id != 0x0f; ++attempt)
    {
        BMI088_IO_Read(false, 0, &id, 1);
        BMI088_IO_DelayMs(5);
    }
    if (id != 0x0f || !BMI088_IO_Write(false, offsetof(Struct_BMI088_Gyro_Register, GYRO_SOFTRESET_WO), 0xb6)) return false;
    BMI088_IO_DelayMs(100);
    if (!BMI088_IO_Read(false, 0, &id, 1) || id != 0x0f) return false;
    const uint8_t config[][2] = {
        {offsetof(Struct_BMI088_Gyro_Register, GYRO_RANGE_RW), 0x00}, // +/-2000 deg/s.
        {offsetof(Struct_BMI088_Gyro_Register, GYRO_BANDWODTH_RW), 0x81}, // 2000 Hz.
        {offsetof(Struct_BMI088_Gyro_Register, GYRO_INT_CTRL_RW), 0x80},
        {offsetof(Struct_BMI088_Gyro_Register, INT3_INT4_IO_CONF_RW), 0x0c},
        {offsetof(Struct_BMI088_Gyro_Register, INT3_INT4_IO_MAP_RW), 0x01},
    };
    for (unsigned i = 0; i < sizeof(config) / sizeof(config[0]); ++i)
    {
        bool verified = false;
        for (unsigned attempt = 0; attempt < 3 && !verified; ++attempt)
        {
            if (!BMI088_IO_Write(false, config[i][0], config[i][1])) continue;
            BMI088_IO_DelayMs(2);
            uint8_t actual = 0xff;
            verified = BMI088_IO_Read(false, config[i][0], &actual, 1) && actual == config[i][1];
        }
        if (!verified) return false;
    }
    return true;
}

void Class_BMI088_Gyro::Decode_Gyro(const uint8_t data[6])
{
    memcpy(&Register.RATE_X_RO, data, 6);
    const float scale = 2000.0f / 32768.0f * 0.017453292519943295f;
    Vector_Raw_Gyro[0][0] = Register.RATE_X_RO * scale;
    Vector_Raw_Gyro[1][0] = Register.RATE_Y_RO * scale;
    Vector_Raw_Gyro[2][0] = Register.RATE_Z_RO * scale;
    Valid_Flag = true;
}
