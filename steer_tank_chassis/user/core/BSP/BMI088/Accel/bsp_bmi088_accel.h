/** BMI088 register driver adapted from USTC-RoboWalker, yssickjgd, 2025. */
#ifndef BSP_BMI088_ACCEL_H
#define BSP_BMI088_ACCEL_H

#include "bsp_bmi088_accel_register.h"
#include "Alg/Matrix/alg_matrix.h"
#include "Alg/PID/alg_pid.h"

extern const float GRAVITY_ACCELERATION;

class Class_BMI088_Accel
{
public:
    bool Init(bool heater_enable = false);
    void Decode_Accel(const uint8_t data[6]);
    void Decode_Temperature(const uint8_t data[2]);
    void Set_Heater_Enable(bool enabled);
    void Update_Heater(bool temperature_fresh);
    bool Get_Heater_Enable() const { return Heater_Enable; }
    bool Get_Valid_Flag() const { return Valid_Flag; }
    float Get_Now_Temperature() const { return Now_Temperature; }
    Class_Matrix_f32<3, 1> Get_Raw_Accel() const { return Vector_Raw_Accel; }

private:
    Struct_BMI088_Accel_Register Register = {};
    Class_Matrix_f32<3, 1> Vector_Raw_Accel;
    Class_PID PID_Temperature;
    float Now_Temperature = 0.0f;
    bool Valid_Flag = false;
    bool Temperature_Valid = false;
    bool Heater_Enable = false;
};

#endif
