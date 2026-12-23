/**
 * @file bsp_bmi088.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief Hardware-independent BMI088 register driver, quaternion EKF, and calibration.
 * @copyright USTC-RoboWalker (c) 2025
 */
#ifndef BSP_BMI088_H
#define BSP_BMI088_H

#include <math.h>
#include <stdint.h>
#include "bmi088_config.h"
#include "Alg/Matrix/alg_matrix.h"
#include "Alg/PID/alg_pid.h"
#include "Alg/Quaternion/alg_quaternion.h"
#include "Alg/Filter/EKF/alg_filter_ekf.h"

extern const float GRAVITY_ACCELERATION;

/**
 * @brief 加速度计寄存器映射
 */
struct Struct_BMI088_Accel_Register
{
    uint8_t ACC_CHIP_ID_RO;
    uint8_t Reserved_0[1];
    uint8_t ACC_ERR_REG_RO;
    uint8_t ACC_STATUS_RO;
    uint8_t Reserved_1[0x11 - 0x03];
    int16_t ACC_X_RO;
    int16_t ACC_Y_RO;
    int16_t ACC_Z_RO;
    uint8_t SENSORTIME_0_RO;
    uint8_t SENSORTIME_1_RO;
    uint8_t SENSORTIME_2_RO;
    uint8_t Reserved_2[0x1c - 0x1a];
    uint8_t ACC_INT_STAT_1_RO;
    uint8_t Reserved_3[0x21 - 0x1d];
    uint8_t TEMP_MSB_RO;
    uint8_t TEMP_LSB_RO;
    uint8_t FIFO_LENGTH_0_RO;
    uint8_t FIFO_LENGTH_1_RO;
    uint8_t FIFO_DATA_RO;
    uint8_t Reserved_4[0x3f - 0x26];
    uint8_t ACC_CONF_RW;
    uint8_t ACC_RANGE_RW;
    uint8_t Reserved_5[0x44 - 0x41];
    uint8_t FIFO_DOWNS_RW;
    uint8_t FIFO_WTM_0_RW;
    uint8_t FIFO_WTM_1_RW;
    uint8_t FIFO_CONFIG_0_RW;
    uint8_t FIFO_CONFIG_1_RW;
    uint8_t Reserved_6[0x52 - 0x49];
    uint8_t INT1_IO_CTRL_RW;
    uint8_t INT2_IO_CTRL_RW;
    uint8_t Reserved_7[0x57 - 0x54];
    uint8_t INT_MAP_DATA_RW;
    uint8_t Reserved_8[0x6c - 0x58];
    uint8_t ACC_SELF_TEST_RW;
    uint8_t Reserved_9[0x7b - 0x6d];
    uint8_t ACC_PWR_CONF_RW;
    uint8_t ACC_PWR_CTRL_RW;
    uint8_t ACC_SOFTRESET_WO;
} __attribute__((packed));

/**
 * @brief 陀螺仪寄存器映射
 */
struct Struct_BMI088_Gyro_Register
{
    uint8_t GYRO_CHIP_ID_RO;
    uint8_t Reserved_0[1];
    int16_t RATE_X_RO;
    int16_t RATE_Y_RO;
    int16_t RATE_Z_RO;
    uint8_t Reserved_1[0x09 - 0x07];
    uint8_t GYRO_INT_STAT_1_RO;
    uint8_t Reserved_2[0x0d - 0x0a];
    uint8_t FIFO_STATUS_RO;
    uint8_t GYRO_RANGE_RW;
    uint8_t GYRO_BANDWODTH_RW;
    uint8_t GYRO_LPM1_RW;
    uint8_t Reserved_3[0x13 - 0x11];
    uint8_t GYRO_SOFTRESET_WO;
    uint8_t GYRO_INT_CTRL_RW;
    uint8_t INT3_INT4_IO_CONF_RW;
    uint8_t Reserved_4[0x17 - 0x16];
    uint8_t INT3_INT4_IO_MAP_RW;
    uint8_t Reserved_5[0x1d - 0x18];
    uint8_t FIFO_WM_EN_RW;
    uint8_t Reserved_6[0x33 - 0x1e];
    uint8_t FIFO_EXT_INT_S_RW;
    uint8_t Reserved_7[0x3b - 0x34];
    uint8_t GURO_SELF_TEST_RWX;
    uint8_t FIFO_CONFIG_0_RW;
    uint8_t FIFO_CONFIG_1_RW;
    uint8_t FIFO_DATA_RO;
} __attribute__((packed));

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

class Class_BMI088
{
public:
    Class_Filter_EKF<4, 3, 3> EKF_Quaternion;

    Class_BMI088();
    void Init();
    bool Set_Gyro_Bias(const float bias_rad_s[3]);
    bool Set_Gyro_Scale(const float scale[3]);
    Class_Matrix_f32<3, 1> Get_Gyro_Bias() const { return Vector_Gyro_Bias; }
    Class_Matrix_f32<3, 1> Get_Gyro_Scale() const { return Vector_Gyro_Scale; }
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
        float Norm = 0.0f;
        uint64_t Timestamp = 0;
    };

    // Donor empirical noise models retained as initial tuning from the original 2000/1600 Hz setup.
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
    Class_Matrix_f32<3, 1> Vector_Raw_Gyro;
    Class_Matrix_f32<3, 1> Vector_Gyro_Bias;
    Class_Matrix_f32<3, 1> Vector_Gyro_Scale;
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
    void Correct_Accel(const Class_Matrix_f32<3, 1> &normalized, float accel_norm);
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

class Class_BMI088_StaticCalibration
{
public:
    bool Start(uint64_t now, const float previous_bias[3]);
    void Poll(uint64_t now, bool temperature_ok, bool sensors_ok);
    void Add_Accel(const float xyz[3], uint64_t timestamp);
    void Add_Gyro(const float xyz[3], uint64_t timestamp);
    void Add_Yaw(float yaw_rad, uint64_t timestamp);
    void Abort(BMI088_CalibrationStatus reason);
    bool Take_Bias_Update(float bias[3]);
    bool Is_Busy() const { return State >= BMI088_CAL_WAIT_TEMPERATURE && State <= BMI088_CAL_VALIDATE; }
    BMI088_CalibrationStatus Get_State() const { return State; }
    uint8_t Get_Progress() const { return Progress; }
    float Get_Drift_Deg_Min() const { return Drift; }

private:
    struct Statistics
    {
        uint32_t Count = 0;
        float Mean[3] = {}, M2[3] = {};
        void Clear();
        void Add(const float xyz[3]);
    } Gyro_Total, Gyro_Block, Accel_Block;
    BMI088_CalibrationStatus State = BMI088_CAL_IDLE;
    uint8_t Progress = 0;
    float Drift = 0, Previous_Bias[3] = {}, Desired_Bias[3] = {}, Reference_Accel[3] = {};
    bool Pending_Bias = false, Candidate_Live = false, Has_Reference = false, Temperature_Stable = false;
    bool Validation_Complete = false;
    bool Tail_Block_Validated = false;
    uint64_t Phase_Start = 0, Stable_Start = 0, Block_Start = 0, Last_Gyro = 0, Last_Accel = 0;
    uint64_t Yaw_Start = 0, Yaw_Last_Time = 0;
    uint64_t Guard_Time = 0, Final_Block_Time = 0;
    uint32_t Yaw_Count = 0;
    float Yaw_Previous = 0, Yaw_Unwrapped = 0, Yaw_Min = 0, Yaw_Max = 0;
    float Mean_Time = 0, Mean_Yaw = 0, Sum_TT = 0, Sum_TY = 0;
    bool Sampling() const { return State == BMI088_CAL_COLLECT || State == BMI088_CAL_VALIDATE; }
    bool Check_Block(uint64_t now);
};

/**
 * @brief Lightweight thermal-gated online stationary gyro bias tracker (ZUPT).
 *
 * Evaluates 250 ms windows of raw gyro + accel samples. Only after 2 consecutive
 * stationary windows (0.5 s) under stable temperature/sensor health does it
 * gently nudge the active gyro bias within +/-0.008 rad/s around baseline.
 */
class Class_BMI088_OnlineZupt
{
public:
    void Init(const float baseline_bias[3])
    {
        Set_Baseline(baseline_bias);
        Reset();
    }

    void Set_Baseline(const float baseline_bias[3])
    {
        if (baseline_bias == nullptr) return;
        for (unsigned i = 0; i < 3; ++i)
        {
            if (isfinite(baseline_bias[i])) Baseline_Bias[i] = baseline_bias[i];
        }
        Has_Baseline = true;
    }

    void Reset()
    {
        Still_Blocks = 0U;
        ResetBlock(0ULL);
    }

    void Add_Gyro(const float raw_rad_s[3], const float current_bias[3], uint64_t timestamp_us)
    {
        if (raw_rad_s == nullptr || current_bias == nullptr) return;
        for (unsigned i = 0; i < 3; ++i)
        {
            if (!isfinite(raw_rad_s[i]) || !isfinite(current_bias[i])) return;
        }
        if (Block_Start_Us == 0ULL) Block_Start_Us = timestamp_us;
        ++Gyro_Count;
        for (unsigned i = 0; i < 3; ++i)
        {
            const float g = raw_rad_s[i];
            const float dev = fabsf(g - current_bias[i]);
            Gyro_Sum[i] += g;
            Gyro_Sq_Sum[i] += g * g;
            if (dev > Gyro_Max_Dev[i]) Gyro_Max_Dev[i] = dev;
        }
    }

    void Add_Accel(const float accel_mps2[3], uint64_t timestamp_us)
    {
        if (accel_mps2 == nullptr) return;
        float sq = 0.0f;
        for (unsigned i = 0; i < 3; ++i)
        {
            if (!isfinite(accel_mps2[i])) return;
            sq += accel_mps2[i] * accel_mps2[i];
        }
        if (Block_Start_Us == 0ULL) Block_Start_Us = timestamp_us;
        const float norm = sqrtf(sq);
        Accel_Norm_Sum += norm;
        if (Accel_Count == 0U)
        {
            for (unsigned i = 0; i < 3; ++i) Accel_Min[i] = Accel_Max[i] = accel_mps2[i];
        }
        else
        {
            for (unsigned i = 0; i < 3; ++i)
            {
                if (accel_mps2[i] < Accel_Min[i]) Accel_Min[i] = accel_mps2[i];
                if (accel_mps2[i] > Accel_Max[i]) Accel_Max[i] = accel_mps2[i];
            }
        }
        ++Accel_Count;
    }

    bool Poll(uint64_t now_us, bool allow_update, const float current_bias[3], float next_bias[3])
    {
        if (!allow_update || !Has_Baseline || current_bias == nullptr || next_bias == nullptr)
        {
            Reset();
            return false;
        }
        if (Block_Start_Us == 0ULL)
        {
            Block_Start_Us = now_us;
            return false;
        }
        if (now_us < Block_Start_Us || (now_us - Block_Start_Us) < WINDOW_US)
        {
            return false;
        }

        const bool is_still = EvaluateStillness(current_bias);
        float candidate[3] = {current_bias[0], current_bias[1], current_bias[2]};
        bool updated = false;
        if (is_still)
        {
            if (Still_Blocks < REQUIRED_STILL_BLOCKS) ++Still_Blocks;
            if (Still_Blocks >= REQUIRED_STILL_BLOCKS)
            {
                const float inv_n = 1.0f / static_cast<float>(Gyro_Count);
                for (unsigned i = 0; i < 3; ++i)
                {
                    const float mean = Gyro_Sum[i] * inv_n;
                    float b = current_bias[i] + UPDATE_ALPHA * (mean - current_bias[i]);
                    const float lo = Baseline_Bias[i] - MAX_DRIFT_FROM_BASELINE_RAD_S;
                    const float hi = Baseline_Bias[i] + MAX_DRIFT_FROM_BASELINE_RAD_S;
                    if (b < lo) b = lo;
                    if (b > hi) b = hi;
                    candidate[i] = b;
                }
                for (unsigned i = 0; i < 3; ++i) next_bias[i] = candidate[i];
                updated = true;
            }
        }
        else
        {
            Still_Blocks = 0U;
        }

        ResetBlock(now_us);
        return updated;
    }

private:
    static const uint64_t WINDOW_US = 250000ULL;
    static const uint32_t MIN_GYRO_SAMPLES = 200U;
    static const uint32_t MIN_ACCEL_SAMPLES = 100U;
    static const uint8_t REQUIRED_STILL_BLOCKS = 2U;
    static constexpr float GRAVITY_MPS2 = 9.80665f;
    static constexpr float MAX_MEAN_OFFSET_RAD_S = 0.012f;
    static constexpr float MAX_GYRO_VAR_RAD2_S2 = 0.0004f;
    static constexpr float MAX_GYRO_PEAK_DEV_RAD_S = 0.07f;
    static constexpr float MAX_ACCEL_NORM_ERR_MPS2 = 0.35f;
    static constexpr float MAX_ACCEL_SPAN_MPS2 = 0.8f;
    static constexpr float UPDATE_ALPHA = 0.08f;
    static constexpr float MAX_DRIFT_FROM_BASELINE_RAD_S = 0.008f;

    float Baseline_Bias[3] = {0.0f, 0.0f, 0.0f};
    bool Has_Baseline = false;
    uint64_t Block_Start_Us = 0ULL;
    uint8_t Still_Blocks = 0U;

    uint32_t Gyro_Count = 0U;
    float Gyro_Sum[3] = {0.0f, 0.0f, 0.0f};
    float Gyro_Sq_Sum[3] = {0.0f, 0.0f, 0.0f};
    float Gyro_Max_Dev[3] = {0.0f, 0.0f, 0.0f};

    uint32_t Accel_Count = 0U;
    float Accel_Norm_Sum = 0.0f;
    float Accel_Min[3] = {0.0f, 0.0f, 0.0f};
    float Accel_Max[3] = {0.0f, 0.0f, 0.0f};

    void ResetBlock(uint64_t start_us)
    {
        Block_Start_Us = start_us;
        Gyro_Count = 0U;
        Accel_Count = 0U;
        Accel_Norm_Sum = 0.0f;
        for (unsigned i = 0; i < 3; ++i)
        {
            Gyro_Sum[i] = 0.0f;
            Gyro_Sq_Sum[i] = 0.0f;
            Gyro_Max_Dev[i] = 0.0f;
            Accel_Min[i] = 0.0f;
            Accel_Max[i] = 0.0f;
        }
    }

    bool EvaluateStillness(const float current_bias[3]) const
    {
        if (Gyro_Count < MIN_GYRO_SAMPLES || Accel_Count < MIN_ACCEL_SAMPLES) return false;
        const float mean_norm = Accel_Norm_Sum / static_cast<float>(Accel_Count);
        if (fabsf(mean_norm - GRAVITY_MPS2) >= MAX_ACCEL_NORM_ERR_MPS2) return false;

        const float inv_g = 1.0f / static_cast<float>(Gyro_Count);
        for (unsigned i = 0; i < 3; ++i)
        {
            const float mean = Gyro_Sum[i] * inv_g;
            if (fabsf(mean - current_bias[i]) >= MAX_MEAN_OFFSET_RAD_S) return false;
            const float var = (Gyro_Sq_Sum[i] * inv_g) - (mean * mean);
            if (!isfinite(var) || var >= MAX_GYRO_VAR_RAD2_S2) return false;
            if (Gyro_Max_Dev[i] >= MAX_GYRO_PEAK_DEV_RAD_S) return false;
            if ((Accel_Max[i] - Accel_Min[i]) >= MAX_ACCEL_SPAN_MPS2) return false;
        }
        return true;
    }
};

extern Class_BMI088 BSP_BMI088;

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Accel() const
{
    return (Vector_Original_Accel);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Gyro() const
{
    return (Vector_Original_Gyro);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Euler_Angle() const
{
    return (Vector_Euler_Angle);
}

inline Class_Matrix_f32<3, 3> Class_BMI088::Get_Rotation_Matrix() const
{
    return (Matrix_Rotation);
}

inline Class_Matrix_f32<4, 1> Class_BMI088::Get_Axis_Angle() const
{
    return (Vector_Axis_Angle);
}

inline Class_Quaternion_f32 Class_BMI088::Get_Quaternion() const
{
    return (Quarternion);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel_Body()
{
    return (Vector_Accel_Body);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro_Body()
{
    return (Vector_Gyro_Body);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel_Odom()
{
    return (Vector_Accel_Odom);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro_Odom()
{
    return (Vector_Gyro_Odom);
}

inline float Class_BMI088::Get_Accel_Chi_Square_Loss() const
{
    return (Accel_Chi_Square_Loss);
}

inline uint64_t Class_BMI088::Get_Calculating_Time() const
{
    return (Calculating_Time);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
