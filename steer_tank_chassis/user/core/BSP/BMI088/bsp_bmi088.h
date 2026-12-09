/**
 * @file bsp_bmi088.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief Hardware-independent BMI088 quaternion EKF; complete SI samples supplied by caller.
 * @copyright USTC-RoboWalker (c) 2025
 */
#ifndef BSP_BMI088_H
#define BSP_BMI088_H

#include <stdint.h>
#include "Alg/Quaternion/alg_quaternion.h"
#include "Alg/Filter/EKF/alg_filter_ekf.h"

class Class_BMI088
{
public:
    Class_Filter_EKF<4, 3, 3> EKF_Quaternion;

    Class_BMI088();
    void Init();
    bool Set_Gyro_Bias(const float bias_rad_s[3]);
    Class_Matrix_f32<3, 1> Get_Gyro_Bias() const { return Vector_Gyro_Bias; }
    bool Push_Accel(const float xyz[3], uint64_t timestamp_us);
    bool Push_Gyro(const float xyz_rad_s[3], uint64_t timestamp_us);
    // Requests outside [state time, state time + 100 ms] hold the committed state.
    void Update_Output(uint64_t now_us);
    bool Is_Ready() const { return EKF_Init_Finished_Flag; }
    uint64_t Get_State_Timestamp() const { return EKF_Pre_Valid_Timestamp; }
    uint32_t Get_Dropped_Sample_Count() const { return Dropped_Sample_Count; }

    inline Class_Matrix_f32<3, 1> Get_Original_Accel() const;
    inline Class_Matrix_f32<3, 1> Get_Original_Gyro() const;
    inline Class_Matrix_f32<3, 1> Get_Euler_Angle() const;
    inline Class_Matrix_f32<3, 3> Get_Rotation_Matrix() const;
    inline Class_Matrix_f32<4, 1> Get_Axis_Angle() const;
    inline Class_Quaternion_f32 Get_Quaternion() const;
    inline Class_Matrix_f32<3, 1> Get_Accel_Body();
    inline Class_Matrix_f32<3, 1> Get_Gyro_Body();
    inline Class_Matrix_f32<3, 1> Get_Accel_Odom();
    inline Class_Matrix_f32<3, 1> Get_Gyro_Odom();
    inline float Get_Accel_Chi_Square_Loss() const;
    inline uint64_t Get_Calculating_Time() const;

protected:
    static const uint64_t GAP_TIMEOUT_US = 100000;
    static const unsigned ACCEL_PENDING_CAPACITY = 8;
    struct Struct_Pending_Accel
    {
        Class_Matrix_f32<3, 1> Normalized;
        uint64_t Timestamp = 0;
    };

    // Donor empirical noise models retained as initial tuning at 2000/1600 Hz.
    // Q is gyro-sample covariance, mapped by F_W (which includes actual dt);
    // R is normalized-accel covariance. Board tuning still requires noise measurements.
    const float EKF_Q[9] = {0.865f, 0, 0, 0, 0.975f, 0, 0, 0, 1.077f};
    const float EKF_R[9] = {0.446f, 0, 0, 0, 0.476f, 0, 0, 0, 0.537f};
    bool EKF_Init_Finished_Flag = false;
    bool Has_Accel = false;
    bool Has_Gyro = false;
    uint64_t Latest_Accel_Timestamp = 0;
    uint64_t Latest_Gyro_Timestamp = 0;
    uint64_t EKF_Pre_Valid_Timestamp = 0;
    uint32_t Dropped_Sample_Count = 0;
    Struct_Pending_Accel Pending_Accel[ACCEL_PENDING_CAPACITY];
    unsigned Pending_Head = 0;
    unsigned Pending_Count = 0;
    float Valid_D_T = 0;
    Class_Matrix_f32<3, 1> Vector_Original_Accel;
    Class_Matrix_f32<3, 1> Vector_Original_Gyro;
    Class_Matrix_f32<3, 1> Vector_Gyro_Bias;
    Class_Matrix_f32<3, 1> Vector_Normalized_Accel;
    Class_Matrix_f32<3, 1> Vector_Euler_Angle;
    Class_Matrix_f32<3, 3> Matrix_Rotation;
    Class_Matrix_f32<4, 1> Vector_Axis_Angle;
    Class_Quaternion_f32 Quarternion;
    Class_Matrix_f32<3, 1> Vector_Accel_Body;
    Class_Matrix_f32<3, 1> Vector_Gyro_Body;
    Class_Matrix_f32<3, 1> Vector_Accel_Odom;
    Class_Matrix_f32<3, 1> Vector_Gyro_Odom;
    float Accel_Chi_Square_Loss = 0;
    uint64_t Calculating_Time = 0;

    void Initialize_Tilt(const Class_Matrix_f32<3, 1> &normalized, uint64_t timestamp_us);
    bool Recover_Gap(uint64_t timestamp_us);
    void Predict_To(uint64_t timestamp_us);
    void Correct_Accel(const Class_Matrix_f32<3, 1> &normalized);
    void Pop_Accel();
    bool Normalize_Posterior();
    void Accel_Chi_Square_Calculate();

    static Class_Matrix_f32<4, 1> EKF_Function_F(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T);
    static Class_Matrix_f32<4, 4> EKF_Function_Jacobian_F_X(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T);
    static Class_Matrix_f32<4, 3> EKF_Function_Jacobian_F_W(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T);
    static Class_Matrix_f32<3, 1> EKF_Function_H(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T);
    static Class_Matrix_f32<3, 4> EKF_Function_Jacobian_H_X(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T);
    static Class_Matrix_f32<3, 3> EKF_Function_Jacobian_H_V(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T);
};

extern Class_BMI088 BSP_BMI088;

/**
 * @brief 获取加速度计校正后的原始数据
 *
 * @return 加速度计原始数据, 单位m/s²
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Accel() const
{
    return (Vector_Original_Accel);
}

/**
 * @brief 获取陀螺仪校正后的原始数据
 *
 * @return 陀螺仪原始数据, 单位rad/s
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Gyro() const
{
    return (Vector_Original_Gyro);
}

/**
 * @brief 获取Euler角
 *
 * @return Euler角, 单位rad
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Euler_Angle() const
{
    return (Vector_Euler_Angle);
}

/**
 * @brief 获取旋转矩阵
 *
 * @return 旋转矩阵
 */
inline Class_Matrix_f32<3, 3> Class_BMI088::Get_Rotation_Matrix() const
{
    return (Matrix_Rotation);
}

/**
 * @brief 获取轴角式的轴
 *
 * @return 轴角式
 */
inline Class_Matrix_f32<4, 1> Class_BMI088::Get_Axis_Angle() const
{
    return (Vector_Axis_Angle);
}

/**
 * @brief 获取四元数
 *
 */
inline Class_Quaternion_f32 Class_BMI088::Get_Quaternion() const
{
    return (Quarternion);
}

/**
 * @brief 获取机体坐标系下的加速度
 *
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel_Body()
{
    return (Vector_Accel_Body);
}

/**
 * @brief 获取机体坐标系下的角速度
 *
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro_Body()
{
    return (Vector_Gyro_Body);
}

/**
 * @brief 获取大地坐标系下的加速度
 *
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel_Odom()
{
    return (Vector_Accel_Odom);
}

/**
 * @brief 获取大地坐标系下的角速度
 *
 */
inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro_Odom()
{
    return (Vector_Gyro_Odom);
}

/**
 * @brief 获取加速度计卡方检验残差
 *
 * @return 加速度计卡方检验残差
 */
inline float Class_BMI088::Get_Accel_Chi_Square_Loss() const
{
    return (Accel_Chi_Square_Loss);
}

/**
 * @brief 获取计算时间
 *
 * @return 0; portable filter has no hardware clock. Caller measures execution time in us.
 */
inline uint64_t Class_BMI088::Get_Calculating_Time() const
{
    return (Calculating_Time);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
