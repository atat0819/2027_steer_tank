/**
 * @file bsp_bmi088.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088 register driver, quaternion EKF, and static calibration.
 * @copyright USTC-RoboWalker (c) 2025
 */
#include "bsp_bmi088.h"
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <float.h>

const float GRAVITY_ACCELERATION = 9.80665f;
Class_BMI088 BSP_BMI088;

namespace
{
const uint64_t CAL_SECOND = 1000000;
const uint64_t CAL_FIT_TIME = 60 * CAL_SECOND;
const uint64_t CAL_VALIDATION_TIME = 60 * CAL_SECOND;
const uint64_t CAL_SETTLE_TIME = 5 * CAL_SECOND;
const float CAL_RAD = 0.017453292519943295f;

bool Valid_Vector(const float xyz[3], bool require_nonzero)
{
    if (xyz == nullptr) return false;
    float norm_square = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!isfinite(xyz[i])) return false;
        norm_square += xyz[i] * xyz[i];
    }
    return isfinite(norm_square) && (!require_nonzero || norm_square > 1e-12f);
}

bool Cal_Finite(const float xyz[3])
{
    return isfinite(xyz[0]) && isfinite(xyz[1]) && isfinite(xyz[2]);
}
}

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
        {offsetof(Struct_BMI088_Accel_Register, ACC_CONF_RW), 0xab}, // 800 Hz.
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
        {offsetof(Struct_BMI088_Gyro_Register, GYRO_BANDWODTH_RW), 0x82}, // 1000 Hz, 116 Hz bandwidth.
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

Class_BMI088::Class_BMI088()
{
    Vector_Gyro_Bias = Namespace_ALG_Matrix::Zero<3, 1>();
    for (unsigned i = 0; i < 3; ++i) Vector_Gyro_Scale[i][0] = 1.0f;
#if BMI088_USE_BOARD_GYRO_CALIBRATION
    Vector_Gyro_Bias = Class_Matrix_f32<3, 1>(BMI088_Calibration::Gyro_Bias);
    Vector_Gyro_Scale = Class_Matrix_f32<3, 1>(BMI088_Calibration::Gyro_Scale);
#endif
}

bool Class_BMI088::Set_Gyro_Bias(const float bias_rad_s[3])
{
    if (!Valid_Vector(bias_rad_s, false)) return false;
    Vector_Gyro_Bias = Class_Matrix_f32<3, 1>(bias_rad_s);
    if (Has_Gyro)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            Vector_Original_Gyro[i][0] = (Vector_Raw_Gyro[i][0] - Vector_Gyro_Bias[i][0]) * Vector_Gyro_Scale[i][0];
        }
    }
    return true;
}

bool Class_BMI088::Set_Gyro_Scale(const float scale[3])
{
    if (!Valid_Vector(scale, true)) return false;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (scale[i] < 0.5f || scale[i] > 1.5f) return false;
    }
    Vector_Gyro_Scale = Class_Matrix_f32<3, 1>(scale);
    if (Has_Gyro)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            Vector_Original_Gyro[i][0] = (Vector_Raw_Gyro[i][0] - Vector_Gyro_Bias[i][0]) * Vector_Gyro_Scale[i][0];
        }
    }
    return true;
}

void Class_BMI088::Init()
{
    EKF_Init_Finished_Flag = false;
    Has_Accel = false;
    Has_Gyro = false;
    Latest_Accel_Timestamp = 0;
    Latest_Gyro_Timestamp = 0;
    EKF_Pre_Valid_Timestamp = 0;
    Dropped_Sample_Count = 0;
    Pending_Head = 0;
    Pending_Count = 0;
    Valid_D_T = 0;
    Accel_Chi_Square_Loss = 0;
    Calculating_Time = 0;
    Vector_Original_Accel = Namespace_ALG_Matrix::Zero<3, 1>();
    Vector_Original_Gyro = Namespace_ALG_Matrix::Zero<3, 1>();
    Vector_Raw_Gyro = Namespace_ALG_Matrix::Zero<3, 1>();
    Vector_Normalized_Accel = Namespace_ALG_Matrix::Zero<3, 1>();
    Quarternion = Class_Quaternion_f32();
    EKF_Quaternion.Init(Class_Matrix_f32<3, 3>(EKF_Q), Class_Matrix_f32<3, 3>(EKF_R),
        Namespace_ALG_Matrix::Identity<4, 4>(), Quarternion);
    EKF_Quaternion.Config_Nonlinear_State_Model(EKF_Function_F, EKF_Function_Jacobian_F_X, EKF_Function_Jacobian_F_W);
    EKF_Quaternion.Config_Nonlinear_Measurement_Model(EKF_Function_H, EKF_Function_Jacobian_H_X, EKF_Function_Jacobian_H_V);
    EKF_Quaternion.Vector_X_Prior = EKF_Quaternion.Vector_X;
    EKF_Quaternion.Matrix_P_Prior = EKF_Quaternion.Matrix_P;
    Update_Output(0);
}

void Class_BMI088::Initialize_Tilt(const Class_Matrix_f32<3, 1> &normalized, uint64_t timestamp_us)
{
    const float euler[3] = {0, asinf(Basic_Math_Constrain(-normalized[0][0], -1.0f, 1.0f)),
        atan2f(normalized[1][0], normalized[2][0])};
    const Class_Matrix_f32<4, 1> q = Namespace_ALG_Quaternion::From_Euler_Angle(Class_Matrix_f32<3, 1>(euler)).Get_Normalization();
    EKF_Quaternion.Init(Class_Matrix_f32<3, 3>(EKF_Q), Class_Matrix_f32<3, 3>(EKF_R),
        Namespace_ALG_Matrix::Identity<4, 4>(), q);
    Normalize_Posterior();
    EKF_Pre_Valid_Timestamp = timestamp_us;
    EKF_Init_Finished_Flag = true;
    Accel_Chi_Square_Loss = 0;
    Update_Output(timestamp_us);
}

bool Class_BMI088::Push_Accel(const float xyz[3], uint64_t timestamp_us)
{
    if (!Valid_Vector(xyz, true) || (Has_Accel && timestamp_us <= Latest_Accel_Timestamp) ||
        timestamp_us < EKF_Pre_Valid_Timestamp)
    {
        ++Dropped_Sample_Count;
        return false;
    }
    Vector_Original_Accel = Class_Matrix_f32<3, 1>(xyz);
    const float accel_norm = Vector_Original_Accel.Get_Modulus();
    Vector_Normalized_Accel = Vector_Original_Accel.Get_Normalization();
    Latest_Accel_Timestamp = timestamp_us;
    Has_Accel = true;
    if (!EKF_Init_Finished_Flag)
    {
        Initialize_Tilt(Vector_Normalized_Accel, timestamp_us);
        Pending_Head = 0;
        Pending_Count = 0;
    }
    else if (timestamp_us == EKF_Pre_Valid_Timestamp)
    {
        Correct_Accel(Vector_Normalized_Accel, accel_norm);
    }
    else
    {
        // Preserve acquisition times through the next gyro interval. A bounded
        // FIFO handles short scheduling bursts; overwriting is explicitly counted.
        if (Pending_Count == ACCEL_PENDING_CAPACITY)
        {
            Pop_Accel();
            ++Dropped_Sample_Count;
        }
        const unsigned index = (Pending_Head + Pending_Count) % ACCEL_PENDING_CAPACITY;
        Pending_Accel[index].Normalized = Vector_Normalized_Accel;
        Pending_Accel[index].Norm = accel_norm;
        Pending_Accel[index].Timestamp = timestamp_us;
        ++Pending_Count;
    }
    return true;
}

void Class_BMI088::Pop_Accel()
{
    Pending_Head = (Pending_Head + 1) % ACCEL_PENDING_CAPACITY;
    --Pending_Count;
}

bool Class_BMI088::Recover_Gap(uint64_t timestamp_us)
{
    bool found = false;
    uint64_t accel_time = 0;
    Class_Matrix_f32<3, 1> accel;
    while (Pending_Count && Pending_Accel[Pending_Head].Timestamp <= timestamp_us)
    {
        accel_time = Pending_Accel[Pending_Head].Timestamp;
        accel = Pending_Accel[Pending_Head].Normalized;
        found = true;
        Pop_Accel();
    }
    if (Has_Accel && Latest_Accel_Timestamp <= timestamp_us &&
        (!found || Latest_Accel_Timestamp >= accel_time))
    {
        accel_time = Latest_Accel_Timestamp;
        accel = Vector_Original_Accel.Get_Normalization();
        found = true;
    }
    if (!found || timestamp_us - accel_time > GAP_TIMEOUT_US)
    {
        EKF_Init_Finished_Flag = false;
        return false;
    }
    Initialize_Tilt(accel, accel_time);
    return true;
}

bool Class_BMI088::Push_Gyro(const float xyz_rad_s[3], uint64_t timestamp_us)
{
    if (!Valid_Vector(xyz_rad_s, false) || (Has_Gyro && timestamp_us <= Latest_Gyro_Timestamp) ||
        timestamp_us < EKF_Pre_Valid_Timestamp)
    {
        ++Dropped_Sample_Count;
        return false;
    }
    Vector_Raw_Gyro = Class_Matrix_f32<3, 1>(xyz_rad_s);
    for (unsigned i = 0; i < 3; ++i)
    {
        Vector_Original_Gyro[i][0] = (Vector_Raw_Gyro[i][0] - Vector_Gyro_Bias[i][0]) * Vector_Gyro_Scale[i][0];
    }
    Latest_Gyro_Timestamp = timestamp_us;
    Has_Gyro = true;
    if (!EKF_Init_Finished_Flag) return true;
    // Check ordering before every unsigned timestamp subtraction.
    if (timestamp_us - EKF_Pre_Valid_Timestamp > GAP_TIMEOUT_US && !Recover_Gap(timestamp_us)) return true;
    while (Pending_Count && Pending_Accel[Pending_Head].Timestamp <= timestamp_us)
    {
        const auto sample = Pending_Accel[Pending_Head];
        Pop_Accel();
        if (sample.Timestamp < EKF_Pre_Valid_Timestamp)
        {
            ++Dropped_Sample_Count;
            continue;
        }
        Predict_To(sample.Timestamp);
        Correct_Accel(sample.Normalized, sample.Norm);
    }
    Predict_To(timestamp_us);
    return true;
}

void Class_BMI088::Predict_To(uint64_t timestamp_us)
{
    Valid_D_T = (timestamp_us - EKF_Pre_Valid_Timestamp) * 1e-6f;
    EKF_Quaternion.Set_D_T(Valid_D_T);
    EKF_Quaternion.Vector_U = Vector_Original_Gyro;
    // Donor approximation: the latest gyro represents this complete interval.
    EKF_Quaternion.TIM_Predict_PeriodElapsedCallback();
    EKF_Pre_Valid_Timestamp = timestamp_us;
}

void Class_BMI088::Correct_Accel(const Class_Matrix_f32<3, 1> &normalized, float accel_norm)
{
    Vector_Normalized_Accel = normalized;
    const float dev = fabsf(accel_norm - GRAVITY_ACCELERATION);
    if (!isfinite(accel_norm) || dev > 1.0f)
    {
        Accel_Chi_Square_Loss = FLT_MAX;
        return;
    }
    float r_scale = 1.0f;
    if (dev > 0.25f)
    {
        const float excess = (dev - 0.25f) / 0.25f;
        r_scale += 16.0f * excess * excess;
    }
    if (Has_Gyro)
    {
        const float omega_norm = Vector_Original_Gyro.Get_Modulus();
        if (omega_norm > 0.7f)
        {
            const float w_excess = omega_norm - 0.7f;
            r_scale += 12.0f * w_excess * w_excess;
        }
    }
    const float p_trace = EKF_Quaternion.Matrix_P[0][0] + EKF_Quaternion.Matrix_P[1][1] +
        EKF_Quaternion.Matrix_P[2][2] + EKF_Quaternion.Matrix_P[3][3];
    if (p_trace < 0.05f)
    {
        const auto err = normalized - EKF_Function_H(EKF_Quaternion.Vector_X, Valid_D_T);
        const float err_sq = err[0][0] * err[0][0] + err[1][0] * err[1][0] + err[2][0] * err[2][0];
        if (err_sq > 0.04f)
        {
            r_scale *= (1.0f + 40.0f * (err_sq - 0.04f));
        }
    }
    EKF_Quaternion.Vector_X_Prior = EKF_Quaternion.Vector_X;
    EKF_Quaternion.Matrix_P_Prior = EKF_Quaternion.Matrix_P;
    Accel_Chi_Square_Calculate();
    if (isfinite(Accel_Chi_Square_Loss) && Accel_Chi_Square_Loss <= 5.0f)
    {
        auto saved_r = EKF_Quaternion.Matrix_R;
        EKF_Quaternion.Matrix_R = saved_r * r_scale;
        EKF_Quaternion.Vector_Z = normalized;
        EKF_Quaternion.TIM_Update_PeriodElapsedCallback();
        // Remove any projection onto the unobservable global-Yaw tangent before normalization.
        auto qp = EKF_Quaternion.Vector_X_Prior;
        Class_Matrix_f32<4, 1> v_yaw;
        v_yaw[0][0] = -qp[3][0];
        v_yaw[1][0] = -qp[2][0];
        v_yaw[2][0] = qp[1][0];
        v_yaw[3][0] = qp[0][0];
        auto delta_q = EKF_Quaternion.Vector_X - qp;
        const float yaw_proj = (v_yaw.Get_Transpose() * delta_q)[0][0];
        EKF_Quaternion.Vector_X = qp + (delta_q - v_yaw * yaw_proj);
        if (!Normalize_Posterior())
        {
            EKF_Quaternion.Vector_X = EKF_Quaternion.Vector_X_Prior;
            EKF_Quaternion.Matrix_P = EKF_Quaternion.Matrix_P_Prior;
            ++Dropped_Sample_Count;
        }
        EKF_Quaternion.Matrix_R = saved_r;
    }
}

bool Class_BMI088::Normalize_Posterior()
{
    const float norm = EKF_Quaternion.Vector_X.Get_Modulus();
    if (!isfinite(norm) || norm < 1e-6f) return false;
    const float inv_norm = 1.0f / norm;
    const float inv_norm_sq = inv_norm * inv_norm;
    const float q[4] = {
        EKF_Quaternion.Vector_X[0][0] * inv_norm,
        EKF_Quaternion.Vector_X[1][0] * inv_norm,
        EKF_Quaternion.Vector_X[2][0] * inv_norm,
        EKF_Quaternion.Vector_X[3][0] * inv_norm
    };

    // Rank-1 vector projection of P onto tangent space orthogonal to q:
    // C = (I - q q^T) * P_sym * (I - q q^T) * inv_norm_sq
    float p_sym[4][4];
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i; j < 4; ++j)
        {
            const float val = 0.5f * (EKF_Quaternion.Matrix_P[i][j] + EKF_Quaternion.Matrix_P[j][i]);
            if (!isfinite(val)) return false;
            p_sym[i][j] = val;
            p_sym[j][i] = val;
        }
    }
    float w_q[4] = {};
    for (int i = 0; i < 4; ++i)
    {
        w_q[i] = p_sym[i][0] * q[0] + p_sym[i][1] * q[1] + p_sym[i][2] * q[2] + p_sym[i][3] * q[3];
    }
    const float q_p_q = q[0] * w_q[0] + q[1] * w_q[1] + q[2] * w_q[2] + q[3] * w_q[3];
    float cov[4][4];
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i; j < 4; ++j)
        {
            const float val = (p_sym[i][j] - q[i] * w_q[j] - w_q[i] * q[j] + q_p_q * q[i] * q[j]) * inv_norm_sq;
            cov[i][j] = val;
            cov[j][i] = val;
        }
    }

    // Decouple and bound the unobservable global Yaw direction v = [-q3, -q2, q1, q0]^T
    // in O(16) vector form so stale large Yaw variance cannot cross-couple into accel updates.
    const float v[4] = {-q[3], -q[2], q[1], q[0]};
    float w_y[4] = {};
    for (int i = 0; i < 4; ++i)
    {
        w_y[i] = cov[i][0] * v[0] + cov[i][1] * v[1] + cov[i][2] * v[2] + cov[i][3] * v[3];
    }
    const float yaw_var_raw = v[0] * w_y[0] + v[1] * w_y[1] + v[2] * w_y[2] + v[3] * w_y[3];
    if (!isfinite(yaw_var_raw)) return false;
    const float yaw_var = Basic_Math_Constrain(yaw_var_raw, 0.0f, 1e-3f);
    const float v_coeff = yaw_var_raw + yaw_var;

    Class_Matrix_f32<4, 4> covariance;
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i; j < 4; ++j)
        {
            const float val = cov[i][j] - v[i] * w_y[j] - w_y[i] * v[j] + v_coeff * v[i] * v[j];
            if (!isfinite(val)) return false;
            covariance[i][j] = val;
            covariance[j][i] = val;
        }
    }
    Class_Quaternion_f32 q_mat(q[0], q[1], q[2], q[3]);
    EKF_Quaternion.Vector_X = q_mat;
    EKF_Quaternion.Matrix_P = covariance;
    EKF_Quaternion.Vector_X_Prior = q_mat;
    EKF_Quaternion.Matrix_P_Prior = covariance;
    return true;
}

void Class_BMI088::Update_Output(uint64_t now_us)
{
    Quarternion = EKF_Quaternion.Vector_X;
    if (EKF_Init_Finished_Flag && Has_Gyro && now_us >= EKF_Pre_Valid_Timestamp &&
        now_us - EKF_Pre_Valid_Timestamp <= GAP_TIMEOUT_US)
    {
        const float dt = (now_us - EKF_Pre_Valid_Timestamp) * 1e-6f;
        Quarternion = EKF_Function_F(EKF_Quaternion.Vector_X, Vector_Original_Gyro, dt);
    }
    Vector_Euler_Angle = Quarternion.Get_Euler_Angle();
    Matrix_Rotation = Quarternion.Get_Rotation_Matrix();
    Vector_Axis_Angle = Quarternion.Get_Axis_Angle();
    const auto gravity_body = Matrix_Rotation.Get_Transpose() * (-Namespace_ALG_Matrix::Axis_Z_3d() * GRAVITY_ACCELERATION);
    Vector_Accel_Body = Vector_Original_Accel + gravity_body;
    Vector_Accel_Odom = Matrix_Rotation * Vector_Accel_Body;
    Vector_Gyro_Body = Vector_Original_Gyro;
    Vector_Gyro_Odom = Matrix_Rotation * Vector_Gyro_Body;
}

/**
 * @brief 四元数状态转移函数
 *
 * @param Vector_X 状态向量
 * @param Vector_U 输入向量
 */
Class_Matrix_f32<4, 1> Class_BMI088::EKF_Function_F(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T)
{
    Class_Matrix_f32<4, 1> matrix_result;

    // 角速度矩阵
    Class_Matrix_f32<4, 4> matrix_omega;
    matrix_omega[0][0] = 0.0f;
    matrix_omega[0][1] = -Vector_U[0][0];
    matrix_omega[0][2] = -Vector_U[1][0];
    matrix_omega[0][3] = -Vector_U[2][0];
    matrix_omega[1][0] = Vector_U[0][0];
    matrix_omega[1][1] = 0.0f;
    matrix_omega[1][2] = Vector_U[2][0];
    matrix_omega[1][3] = -Vector_U[1][0];
    matrix_omega[2][0] = Vector_U[1][0];
    matrix_omega[2][1] = -Vector_U[2][0];
    matrix_omega[2][2] = 0.0f;
    matrix_omega[2][3] = Vector_U[0][0];
    matrix_omega[3][0] = Vector_U[2][0];
    matrix_omega[3][1] = Vector_U[1][0];
    matrix_omega[3][2] = -Vector_U[0][0];
    matrix_omega[3][3] = 0.0f;
    matrix_omega[3][3] = 0.0f;

    matrix_result = (Vector_X + 0.5f * D_T * matrix_omega * Vector_X).Get_Normalization<4, 1>();

    return matrix_result;
}

/**
 * @brief 四元数状态转移函数对状态的雅可比矩阵
 *
 * @param Vector_X 状态向量
 * @param Vector_U 输入向量
 */
Class_Matrix_f32<4, 4> Class_BMI088::EKF_Function_Jacobian_F_X(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T)
{
    Class_Matrix_f32<4, 4> matrix_result;
    Class_Matrix_f32<4, 1> vector_predict;
    Class_Matrix_f32<4, 1> vector_predict_normalized;
    Class_Matrix_f32<4, 4> matrix_normalization_jacobi;

    // 角速度矩阵
    Class_Matrix_f32<4, 4> matrix_omega;
    matrix_omega[0][0] = 0.0f;
    matrix_omega[0][1] = -Vector_U[0][0];
    matrix_omega[0][2] = -Vector_U[1][0];
    matrix_omega[0][3] = -Vector_U[2][0];
    matrix_omega[1][0] = Vector_U[0][0];
    matrix_omega[1][1] = 0.0f;
    matrix_omega[1][2] = Vector_U[2][0];
    matrix_omega[1][3] = -Vector_U[1][0];
    matrix_omega[2][0] = Vector_U[1][0];
    matrix_omega[2][1] = -Vector_U[2][0];
    matrix_omega[2][2] = 0.0f;
    matrix_omega[2][3] = Vector_U[0][0];
    matrix_omega[3][0] = Vector_U[2][0];
    matrix_omega[3][1] = Vector_U[1][0];
    matrix_omega[3][2] = -Vector_U[0][0];
    matrix_omega[3][3] = 0.0f;

    vector_predict = Vector_X + 0.5f * D_T * matrix_omega * Vector_X;
    vector_predict_normalized = vector_predict.Get_Normalization<4, 1>();
    matrix_normalization_jacobi = 1.0f / vector_predict.Get_Modulus<4, 1>() * (Namespace_ALG_Matrix::Identity<4, 4>() - vector_predict_normalized * vector_predict_normalized.Get_Transpose());
    matrix_result = matrix_normalization_jacobi * (Namespace_ALG_Matrix::Identity<4, 4>() + 0.5f * D_T * matrix_omega);

    return matrix_result;
}

/**
 * @brief 四元数状态转移函数对过程噪声的雅可比矩阵
 *
 * @param Vector_X 状态向量
 * @param Vector_U 输入向量
 * @param D_T 时间间隔
 */
Class_Matrix_f32<4, 3> Class_BMI088::EKF_Function_Jacobian_F_W(const Class_Matrix_f32<4, 1> &Vector_X, const Class_Matrix_f32<3, 1> &Vector_U, const float &D_T)
{
    Class_Matrix_f32<4, 3> matrix_result;
    Class_Matrix_f32<4, 1> vector_predict;
    Class_Matrix_f32<4, 1> vector_predict_normalized;
    Class_Matrix_f32<4, 4> matrix_normalization_jacobi;

    // 四元数矩阵
    Class_Matrix_f32<4, 3> matrix_q;
    matrix_q[0][0] = -Vector_X[1][0];
    matrix_q[0][1] = -Vector_X[2][0];
    matrix_q[0][2] = -Vector_X[3][0];
    matrix_q[1][0] = Vector_X[0][0];
    matrix_q[1][1] = -Vector_X[3][0];
    matrix_q[1][2] = Vector_X[2][0];
    matrix_q[2][0] = Vector_X[3][0];
    matrix_q[2][1] = Vector_X[0][0];
    matrix_q[2][2] = -Vector_X[1][0];
    matrix_q[3][0] = -Vector_X[2][0];
    matrix_q[3][1] = Vector_X[1][0];
    matrix_q[3][2] = Vector_X[0][0];

    // q_matrix * gyro is the same quaternion derivative as omega * q.
    vector_predict = Vector_X + 0.5f * D_T * matrix_q * Vector_U;
    vector_predict_normalized = vector_predict.Get_Normalization<4, 1>();
    matrix_normalization_jacobi = 1.0f / vector_predict.Get_Modulus<4, 1>() * (Namespace_ALG_Matrix::Identity<4, 4>() - vector_predict_normalized * vector_predict_normalized.Get_Transpose());
    matrix_result = matrix_normalization_jacobi * (0.5f * D_T * matrix_q);

    return matrix_result;
}

/**
 * @brief 四元数测量函数
 *
 * @param Vector_X 状态向量
 * @param D_T 时间间隔
 */
Class_Matrix_f32<3, 1> Class_BMI088::EKF_Function_H(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T)
{
    Class_Matrix_f32<3, 1> matrix_result;

    matrix_result[0][0] = 2.0f * (Vector_X[1][0] * Vector_X[3][0] - Vector_X[0][0] * Vector_X[2][0]);
    matrix_result[1][0] = 2.0f * (Vector_X[2][0] * Vector_X[3][0] + Vector_X[0][0] * Vector_X[1][0]);
    matrix_result[2][0] = Vector_X[0][0] * Vector_X[0][0] - Vector_X[1][0] * Vector_X[1][0] - Vector_X[2][0] * Vector_X[2][0] + Vector_X[3][0] * Vector_X[3][0];

    return matrix_result;
}

/**
 * @brief 四元数测量函数对状态的雅可比矩阵
 *
 * @param Vector_X 状态向量
 * @param D_T 时间间隔
 */
Class_Matrix_f32<3, 4> Class_BMI088::EKF_Function_Jacobian_H_X(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T)
{
    Class_Matrix_f32<3, 4> matrix_result;

    matrix_result[0][0] = -2.0f * Vector_X[2][0];
    matrix_result[0][1] = 2.0f * Vector_X[3][0];
    matrix_result[0][2] = -2.0f * Vector_X[0][0];
    matrix_result[0][3] = 2.0f * Vector_X[1][0];

    matrix_result[1][0] = 2.0f * Vector_X[1][0];
    matrix_result[1][1] = 2.0f * Vector_X[0][0];
    matrix_result[1][2] = 2.0f * Vector_X[3][0];
    matrix_result[1][3] = 2.0f * Vector_X[2][0];

    matrix_result[2][0] = 2.0f * Vector_X[0][0];
    matrix_result[2][1] = -2.0f * Vector_X[1][0];
    matrix_result[2][2] = -2.0f * Vector_X[2][0];
    matrix_result[2][3] = 2.0f * Vector_X[3][0];

    return matrix_result;
}

/**
 * @brief 四元数测量函数对测量噪声的雅可比矩阵
 *
 * @param Vector_X 状态向量
 * @param D_T 时间间隔
 */
Class_Matrix_f32<3, 3> Class_BMI088::EKF_Function_Jacobian_H_V(const Class_Matrix_f32<4, 1> &Vector_X, const float &D_T)
{
    return Namespace_ALG_Matrix::Identity<3, 3>();
}

void Class_BMI088::Accel_Chi_Square_Calculate()
{
    const auto error = Vector_Normalized_Accel - EKF_Function_H(EKF_Quaternion.Vector_X, Valid_D_T);
    auto h = EKF_Function_Jacobian_H_X(EKF_Quaternion.Vector_X, Valid_D_T);
    auto innovation = h * EKF_Quaternion.Matrix_P_Prior * h.Get_Transpose() + EKF_Quaternion.Matrix_R;
    Accel_Chi_Square_Loss = FLT_MAX;
    // Matrix::Get_Inverse returns identity on a singular pivot. Check the
    // innovation is positive definite and the returned inverse is usable.
    float lower[3][3] = {};
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j <= i; ++j)
        {
            float value = innovation[i][j];
            if (!isfinite(value)) return;
            for (int k = 0; k < j; ++k) value -= lower[i][k] * lower[j][k];
            if (i == j)
            {
                if (!isfinite(value) || value <= Matrix_Compare_Epsilon) return;
                lower[i][j] = sqrtf(value);
            }
            else lower[i][j] = value / lower[j][j];
        }
    }
    auto inverse = innovation.Get_Inverse();
    const auto identity = innovation * inverse;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            if (!isfinite(identity[i][j]) || fabsf(identity[i][j] - (i == j ? 1.0f : 0.0f)) > 0.001f) return;
        }
    }
    const float loss = (error.Get_Transpose() * inverse * error)[0][0];
    if (isfinite(loss) && loss >= 0) Accel_Chi_Square_Loss = loss;
}

void Class_BMI088_StaticCalibration::Statistics::Clear() {
    Count = 0;
    memset(Mean, 0, sizeof(Mean));
    memset(M2, 0, sizeof(M2));
}
void Class_BMI088_StaticCalibration::Statistics::Add(const float xyz[3]) {
    ++Count;
    for (unsigned i = 0; i < 3; ++i) {
        const float delta = xyz[i] - Mean[i];
        Mean[i] += delta / Count;
        M2[i] += delta * (xyz[i] - Mean[i]);
    }
}

bool Class_BMI088_StaticCalibration::Start(uint64_t now, const float previous_bias[3]) {
    if (Is_Busy() || Pending_Bias || !Cal_Finite(previous_bias)) return false;
    memcpy(Previous_Bias, previous_bias, sizeof(Previous_Bias));
    State = BMI088_CAL_WAIT_TEMPERATURE;
    Phase_Start = now;
    Progress = 0;
    Drift = 0;
    Temperature_Stable = Candidate_Live = Has_Reference = false;
    Validation_Complete = false;
    Tail_Block_Validated = false;
    Guard_Time = Final_Block_Time = 0;
    Yaw_Count = 0;
    Last_Gyro = 0;
    return true;
}

void Class_BMI088_StaticCalibration::Abort(BMI088_CalibrationStatus reason) {
    if (!Is_Busy()) return;
    State = reason;
    if (Candidate_Live) {
        memcpy(Desired_Bias, Previous_Bias, sizeof(Desired_Bias));
        Pending_Bias = true;
    }
    Candidate_Live = false;
}

bool Class_BMI088_StaticCalibration::Take_Bias_Update(float bias[3]) {
    if (!Pending_Bias) return false;
    memcpy(bias, Desired_Bias, sizeof(Desired_Bias));
    Pending_Bias = false;
    return true;
}

void Class_BMI088_StaticCalibration::Poll(uint64_t now, bool temperature_ok, bool sensors_ok) {
    if (!Is_Busy()) return;
    if (!sensors_ok) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if (State == BMI088_CAL_WAIT_TEMPERATURE) {
        if (now - Phase_Start > 300 * CAL_SECOND) { Abort(BMI088_CAL_TEMPERATURE_FAILED); return; }
        if (!temperature_ok) { Temperature_Stable = false; return; }
        if (!Temperature_Stable) { Stable_Start = now; Temperature_Stable = true; }
        if (now - Stable_Start >= 10 * CAL_SECOND) {
            State = BMI088_CAL_COLLECT;
            Phase_Start = Block_Start = now;
            Gyro_Total.Clear(); Gyro_Block.Clear(); Accel_Block.Clear();
        }
        return;
    }
    if (!temperature_ok) { Abort(BMI088_CAL_TEMPERATURE_FAILED); return; }
    if (State == BMI088_CAL_VALIDATE && now - Phase_Start > CAL_SETTLE_TIME + CAL_VALIDATION_TIME + 5 * CAL_SECOND) {
        Abort(BMI088_CAL_DATA_FAILED); return;
    }
    const uint64_t last = Last_Gyro ? Last_Gyro : Phase_Start;
    if (now >= last && now - last > 5000) { Abort(BMI088_CAL_DATA_FAILED); return; }
    Guard_Time = now;
    if (State == BMI088_CAL_COLLECT) {
        const uint64_t value = (now - Phase_Start) * 50 / CAL_FIT_TIME;
        Progress = static_cast<uint8_t>(value < 50 ? value : 49);
    } else {
        const uint64_t elapsed = now - Phase_Start;
        const uint64_t value = elapsed > CAL_SETTLE_TIME ? (elapsed - CAL_SETTLE_TIME) * 50 / CAL_VALIDATION_TIME : 0;
        Progress = static_cast<uint8_t>(50 + (value < 50 ? value : 49));
    }
}

void Class_BMI088_StaticCalibration::Add_Accel(const float xyz[3], uint64_t timestamp) {
    const uint64_t previous = Last_Accel;
    Last_Accel = timestamp;
    if (!Sampling() || timestamp < Phase_Start) return;
    if (previous && (timestamp <= previous || timestamp - previous > 2200)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    const float norm2 = xyz[0]*xyz[0] + xyz[1]*xyz[1] + xyz[2]*xyz[2];
    if (!Cal_Finite(xyz) || norm2 < 64.0f || norm2 > 144.0f) { Abort(BMI088_CAL_MOTION_FAILED); return; }
    Accel_Block.Add(xyz);
}

bool Class_BMI088_StaticCalibration::Check_Block(uint64_t now) {
    if (now - Block_Start < CAL_SECOND) return true;
    if (Gyro_Block.Count < 950 || Accel_Block.Count < 750) { Abort(BMI088_CAL_DATA_FAILED); return false; }
    for (unsigned i = 0; i < 3; ++i) {
        if (fabsf(Gyro_Block.Mean[i]) > CAL_RAD ||
            Gyro_Block.M2[i] / (Gyro_Block.Count - 1) > (1.5f*CAL_RAD)*(1.5f*CAL_RAD) ||
            Accel_Block.M2[i] / (Accel_Block.Count - 1) > 0.04f ||
            (Has_Reference && fabsf(Accel_Block.Mean[i] - Reference_Accel[i]) > 0.15f)) {
            Abort(BMI088_CAL_MOTION_FAILED); return false;
        }
    }
    if (!Has_Reference) {
        memcpy(Reference_Accel, Accel_Block.Mean, sizeof(Reference_Accel));
        Has_Reference = true;
    }
    Gyro_Block.Clear(); Accel_Block.Clear(); Block_Start = now;
    // Commit only after the complete trailing motion block has been checked.
    if (State == BMI088_CAL_VALIDATE && Validation_Complete) {
        Tail_Block_Validated = true;
        Final_Block_Time = now;
    }
    return true;
}

void Class_BMI088_StaticCalibration::Add_Gyro(const float xyz[3], uint64_t timestamp) {
    if (!Sampling() || timestamp < Phase_Start) return;
    if (!Cal_Finite(xyz)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if ((Last_Gyro && (timestamp <= Last_Gyro || timestamp - Last_Gyro > 1800)) ||
        (timestamp > Last_Accel ? timestamp - Last_Accel : Last_Accel - timestamp) > 5000) {
        Abort(BMI088_CAL_DATA_FAILED); return;
    }
    for (unsigned i = 0; i < 3; ++i)
        if (fabsf(xyz[i]) > 10.0f*CAL_RAD) { Abort(BMI088_CAL_MOTION_FAILED); return; }
    Last_Gyro = timestamp;
    Gyro_Block.Add(xyz);
    Gyro_Total.Add(xyz);
    if (!Check_Block(timestamp)) return;
    if (State == BMI088_CAL_COLLECT && timestamp - Phase_Start >= CAL_FIT_TIME) {
        if (Gyro_Total.Count < 57000) { Abort(BMI088_CAL_DATA_FAILED); return; }
        memcpy(Desired_Bias, Gyro_Total.Mean, sizeof(Desired_Bias));
        Pending_Bias = Candidate_Live = true;
        State = BMI088_CAL_VALIDATE;
        Phase_Start = timestamp;
        Gyro_Total.Clear();
        Yaw_Count = 0;
        Progress = 50;
    }
}

void Class_BMI088_StaticCalibration::Add_Yaw(float yaw_rad, uint64_t timestamp) {
    if (State != BMI088_CAL_VALIDATE || timestamp < Phase_Start + CAL_SETTLE_TIME) return;
    if (!isfinite(yaw_rad)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    const bool commit = Tail_Block_Validated && timestamp >= Final_Block_Time &&
        timestamp - Final_Block_Time <= 2000 && Guard_Time == timestamp;
    if (Yaw_Count && (timestamp <= Yaw_Last_Time || (timestamp < Yaw_Last_Time + 10000 && !commit))) return;
    if (!Yaw_Count) {
        Yaw_Start = timestamp;
        Yaw_Previous = yaw_rad;
        Yaw_Unwrapped = Yaw_Min = Yaw_Max = Mean_Time = Mean_Yaw = Sum_TT = Sum_TY = 0;
    } else {
        float delta = yaw_rad - Yaw_Previous;
        const float pi = 3.14159265358979323846f;
        if (delta > pi) delta -= 2*pi;
        if (delta < -pi) delta += 2*pi;
        Yaw_Unwrapped += delta;
        Yaw_Previous = yaw_rad;
    }
    Yaw_Last_Time = timestamp;
    const float time = (timestamp - Yaw_Start) * 1e-6f;
    ++Yaw_Count;
    const float dt = time - Mean_Time, dy = Yaw_Unwrapped - Mean_Yaw;
    Mean_Time += dt / Yaw_Count;
    Mean_Yaw += dy / Yaw_Count;
    Sum_TT += dt * (time - Mean_Time);
    Sum_TY += dt * (Yaw_Unwrapped - Mean_Yaw);
    if (Yaw_Unwrapped < Yaw_Min) Yaw_Min = Yaw_Unwrapped;
    if (Yaw_Unwrapped > Yaw_Max) Yaw_Max = Yaw_Unwrapped;
    if (time > 0 && Sum_TT > 0) {
        const float slope = fabsf(Sum_TY / Sum_TT) / CAL_RAD * 60;
        const float range = (Yaw_Max - Yaw_Min) / CAL_RAD / time * 60;
        Drift = slope > range ? slope : range;
    }
    if (timestamp - Yaw_Start < CAL_VALIDATION_TIME) return;
    if (Yaw_Count < 5000 || Gyro_Total.Count < 57000) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if (!isfinite(Drift) || Drift > BMI088_CALIBRATION_MAX_DRIFT_DEG_MIN) { Abort(BMI088_CAL_DRIFT_FAILED); return; }
    Validation_Complete = true;
    if (commit) {
        State = BMI088_CAL_SUCCESS;
        Candidate_Live = false;
        Progress = 100;
    }
}
