#include "BSP/BMI088/Accel/bsp_bmi088_accel.h"
#include "BSP/BMI088/Gyro/bsp_bmi088_gyro.h"
#include <cassert>
#include <cmath>
#include <cstring>

namespace {
uint8_t registers[2][256];
unsigned writes[2][256];
unsigned read_count;
bool bus_ok = true;
uint16_t heater_compare;
float supply_voltage = 25.2f;
bool supply_valid = true;
}

bool BMI088_IO_Read(bool accel, uint8_t address, uint8_t *data, uint16_t length)
{
    ++read_count;
    if (!bus_ok) return false;
    std::memcpy(data, registers[accel ? 0 : 1] + address, length);
    return true;
}
bool BMI088_IO_Write(bool accel, uint8_t address, uint8_t value)
{
    if (!bus_ok) return false;
    const unsigned device = accel ? 0 : 1;
    ++writes[device][address];
    registers[device][address] = value;
    return true;
}
void BMI088_IO_DelayMs(uint32_t) {}
void BMI088_IO_SetHeaterDuty(uint16_t compare) { heater_compare = compare; }
bool BMI088_IO_GetSupplyVoltage(float *voltage)
{
    *voltage = supply_voltage;
    return supply_valid;
}

int main()
{
    registers[0][0] = 0x1e;
    registers[1][0] = 0x0f;
    registers[0][0x7c] = 3; // Suspended state must actually be written to zero.
    Class_BMI088_Accel accel;
    Class_BMI088_Gyro gyro;
    assert(accel.Init(false));
    assert(writes[0][0x7e] != 0 && registers[0][0x7e] == 0xb6);
    assert(registers[0][0x7d] == 4 && writes[0][0x7c] != 0);
    assert(registers[0][0x7c] == 0);
    assert(registers[0][0x40] == 0xac); // 1600 Hz.
    assert(gyro.Init());
    assert(writes[1][0x0f] != 0 && registers[1][0x0f] == 0);
    assert(registers[1][0x10] == 0x81); // 2000 Hz.

    const uint8_t xyz[] = {0x00, 0x10, 0x00, 0xf0, 0x00, 0x00};
    accel.Decode_Accel(xyz);
    gyro.Decode_Gyro(xyz);
    const auto a = accel.Get_Raw_Accel();
    const auto w = gyro.Get_Raw_Gyro();
    assert(std::fabs(a[0][0] - 3.0f * GRAVITY_ACCELERATION) < 1e-4f);
    assert(std::fabs(a[1][0] + 3.0f * GRAVITY_ACCELERATION) < 1e-4f);
    assert(std::fabs(w[0][0] - 4.36332313f) < 1e-5f);

    const uint8_t below23[] = {0xff, 0xe0};
    accel.Decode_Temperature(below23);
    assert(std::fabs(accel.Get_Now_Temperature() - 22.875f) < 1e-6f);
    accel.Set_Heater_Enable(true);
    accel.Update_Heater(true);
    assert(heater_compare > 0 && heater_compare <= 1000);
    supply_voltage = 24.0f;
    accel.Update_Heater(true);
    assert(std::fabs(heater_compare - 1000.0f * 25.2f * 25.2f / (24.0f * 24.0f)) < 1.1f);
    supply_voltage = 12.6f;
    accel.Update_Heater(true);
    assert(std::fabs(heater_compare - 4000.0f) < 1.1f);
    supply_voltage = 1.0f;
    accel.Update_Heater(true);
    assert(heater_compare == 10000); // Donor limit is the full PWM period after compensation.
    supply_valid = false;
    accel.Update_Heater(true);
    assert(heater_compare == 0);
    supply_valid = true;
    supply_voltage = 0.0f;
    accel.Update_Heater(true);
    assert(heater_compare == 0);
    supply_voltage = NAN;
    accel.Update_Heater(true);
    assert(heater_compare == 0);
    supply_voltage = 25.2f;
    accel.Set_Heater_Enable(false);
    assert(heater_compare == 0);
    accel.Set_Heater_Enable(true);
    accel.Update_Heater(false);
    assert(heater_compare == 0); // No fresh temperature means no heater output.
    const uint8_t overheat[] = {0x28, 0x00}; // 63 degC.
    accel.Decode_Temperature(overheat);
    accel.Update_Heater(true);
    assert(heater_compare == 0);

    bus_ok = false;
    read_count = 0;
    assert(!accel.Init(false));
    assert(read_count <= 5); // Disconnected sensor cannot trap the task forever.
    read_count = 0;
    assert(!gyro.Init());
    assert(read_count <= 5);
}
