/** BMI088 register driver adapted from USTC-RoboWalker, yssickjgd, 2025. */
#ifndef BSP_BMI088_GYRO_H
#define BSP_BMI088_GYRO_H

#include "bsp_bmi088_gyro_register.h"
#include "Alg/Matrix/alg_matrix.h"

class Class_BMI088_Gyro
{
public:
    bool Init();
    void Decode_Gyro(const uint8_t data[6]);
    bool Get_Valid_Flag() const { return Valid_Flag; }
    Class_Matrix_f32<3, 1> Get_Raw_Gyro() const { return Vector_Raw_Gyro; }

private:
    Struct_BMI088_Gyro_Register Register = {};
    Class_Matrix_f32<3, 1> Vector_Raw_Gyro;
    bool Valid_Flag = false;
};

#endif
