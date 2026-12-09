/**
 * @file bsp_bmi088.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief Complete-sample adapter for the donor quaternion EKF.
 * @copyright USTC-RoboWalker (c) 2025
 */
#include "bsp_bmi088.h"
#include "bmi088_calibration.h"
#include <math.h>
#include <float.h>

Class_BMI088 BSP_BMI088;

namespace
{
const float GRAVITY_ACCELERATION = 9.80665f;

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
}

Class_BMI088::Class_BMI088()
{
    Vector_Gyro_Bias = Namespace_ALG_Matrix::Zero<3, 1>();
#if BMI088_USE_BOARD_GYRO_CALIBRATION
    Vector_Gyro_Bias = Class_Matrix_f32<3, 1>(BMI088_Calibration::Gyro_Bias);
#endif
}

bool Class_BMI088::Set_Gyro_Bias(const float bias_rad_s[3])
{
    if (!Valid_Vector(bias_rad_s, false)) return false;
    const Class_Matrix_f32<3, 1> next(bias_rad_s);
    if (Has_Gyro) Vector_Original_Gyro += Vector_Gyro_Bias - next;
    Vector_Gyro_Bias = next;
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
        Correct_Accel(Vector_Normalized_Accel);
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
    Vector_Original_Gyro = Class_Matrix_f32<3, 1>(xyz_rad_s);
    Vector_Original_Gyro -= Vector_Gyro_Bias;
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
        Correct_Accel(sample.Normalized);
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

void Class_BMI088::Correct_Accel(const Class_Matrix_f32<3, 1> &normalized)
{
    Vector_Normalized_Accel = normalized;
    EKF_Quaternion.Vector_X_Prior = EKF_Quaternion.Vector_X;
    EKF_Quaternion.Matrix_P_Prior = EKF_Quaternion.Matrix_P;
    Accel_Chi_Square_Calculate();
    if (isfinite(Accel_Chi_Square_Loss) && Accel_Chi_Square_Loss <= 5.0f)
    {
        EKF_Quaternion.Vector_Z = normalized;
        EKF_Quaternion.TIM_Update_PeriodElapsedCallback();
        if (!Normalize_Posterior())
        {
            EKF_Quaternion.Vector_X = EKF_Quaternion.Vector_X_Prior;
            EKF_Quaternion.Matrix_P = EKF_Quaternion.Matrix_P_Prior;
            ++Dropped_Sample_Count;
        }
    }
}

bool Class_BMI088::Normalize_Posterior()
{
    const float norm = EKF_Quaternion.Vector_X.Get_Modulus();
    if (!isfinite(norm) || norm < 1e-6f) return false;
    auto q = EKF_Quaternion.Vector_X * (1.0f / norm);
    // Transform the covariance with the derivative of q / |q|. Its radial
    // eigenvalue is zero by construction; only the 3-D innovation is inverted.
    auto jacobian = (Namespace_ALG_Matrix::Identity<4, 4>() - q * q.Get_Transpose()) * (1.0f / norm);
    auto covariance = jacobian * EKF_Quaternion.Matrix_P * jacobian.Get_Transpose();
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i; j < 4; ++j)
        {
            const float value = 0.5f * (covariance[i][j] + covariance[j][i]);
            if (!isfinite(value)) return false;
            covariance[i][j] = value;
            covariance[j][i] = value;
        }
    }
    EKF_Quaternion.Vector_X = q;
    EKF_Quaternion.Matrix_P = covariance;
    EKF_Quaternion.Vector_X_Prior = q;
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
