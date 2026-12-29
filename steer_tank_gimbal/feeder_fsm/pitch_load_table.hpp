#ifndef PITCH_LOAD_TABLE_HPP
#define PITCH_LOAD_TABLE_HPP

#include <cmath>
#include <cstddef>

/**
 * @brief Pitch 轴 20 节点静态合成负载（重力 + 双弹簧）查表前馈（枪管 IMU 坐标系）。
 *
 * 参数来源：E:\pitch辨识3.csv，23 参数联合 ISID 拟合（CH7/CH8 同步 25 ms 对齐，阶段 5 验证 R^2 = 0.917）。
 * 索引角度：优先使用枪管 HI12 欧拉角 pitch_current_angle (rad)，覆盖 [-31°, -12°]，步长 1°，
 *           彻底避开电机编码器与枪管之间约 3.55° 的机械间隙/回差；HI12 离线时回退编码器线性映射。
 * 输出单位：N·m，符号与电机下发力矩指令一致（直接叠加到前馈力矩）。
 */
struct PitchStaticLoadTable
{
    static constexpr std::size_t kNodeCount = 20U;
    static constexpr float kPi = 3.14159265358979323846f;
    static constexpr float kDegToRad = kPi / 180.0f;
    static constexpr float kMinAngleDeg = -31.0f;
    static constexpr float kStepDeg = 1.0f;
    static constexpr float kMaxAngleDeg = -12.0f;
    static constexpr float kMinAngleRad = kMinAngleDeg * kDegToRad;
    static constexpr float kStepRad = kStepDeg * kDegToRad;
    static constexpr float kMaxAngleRad = kMaxAngleDeg * kDegToRad;

    // HI12 离线回退时的编码器 -> 枪管角近似线性映射（rad）。
    static constexpr float kEncFallbackSlope = 0.833f;
    static constexpr float kEncFallbackOffsetRad = 49.0f * kDegToRad;

    static constexpr float kNodeTorqueNm[kNodeCount] = {
        -1.681f, -1.611f, -1.645f, -1.776f, -1.503f, // -31° .. -27°
        -1.358f, -1.327f, -1.073f, -0.931f, -0.982f, // -26° .. -22°
        -0.953f, -0.863f, -0.808f, -0.311f, +0.135f, // -21° .. -17°
        +0.257f, +0.511f, +0.848f, +1.129f, +1.640f  // -16° .. -12°
    };

    static float Evaluate(float barrel_imu_rad)
    {
        if (!std::isfinite(barrel_imu_rad))
        {
            return 0.0f;
        }
        if (barrel_imu_rad <= kMinAngleRad)
        {
            return kNodeTorqueNm[0];
        }
        if (barrel_imu_rad >= kMaxAngleRad)
        {
            return kNodeTorqueNm[kNodeCount - 1U];
        }

        const float pos = (barrel_imu_rad - kMinAngleRad) / kStepRad;
        const std::size_t idx = static_cast<std::size_t>(pos);
        if (idx >= kNodeCount - 1U)
        {
            return kNodeTorqueNm[kNodeCount - 1U];
        }
        const float frac = pos - static_cast<float>(idx);
        return kNodeTorqueNm[idx] + frac * (kNodeTorqueNm[idx + 1U] - kNodeTorqueNm[idx]);
    }

    static float EvaluateFromEncoderFallback(float encoder_angle_rad)
    {
        if (!std::isfinite(encoder_angle_rad))
        {
            return 0.0f;
        }
        const float approx_barrel_rad = kEncFallbackSlope * encoder_angle_rad + kEncFallbackOffsetRad;
        return Evaluate(approx_barrel_rad);
    }
};

#endif // PITCH_LOAD_TABLE_HPP
