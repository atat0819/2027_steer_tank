#ifndef PITCH_TORQUE_SWEEP_HPP
#define PITCH_TORQUE_SWEEP_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

/// @brief Pitch 轴静态力矩双向自动扫点助手（35°~67° 每 1° 一点，先正扫后反扫）。
///        输出平滑递增/递减目标角给外环位置 PID，并在每点停稳后采集电机实测力矩均值。
class PitchTorqueSweep
{
public:
    static constexpr float START_DEG = 35.0f;
    static constexpr float END_DEG = 67.0f;
    static constexpr float STEP_DEG = 1.0f;
    static constexpr uint8_t POINT_COUNT = 33U; // 35..67 deg 含端点共 33 点
    static constexpr float RAMP_SPEED_DEG_S = 10.0f;
    static constexpr uint32_t SETTLE_MS = 600U;
    static constexpr uint32_t SAMPLE_MS = 400U;
    static constexpr uint32_t MAX_STEP_GAP_MS = 50U;

    enum class State : uint8_t
    {
        Idle = 0,
        RampToStart,
        SweepUp,
        SweepDown,
        Done
    };

    // 以下字段供 Keil LiveWatch 直接观测或采集结束后读取
    State state = State::Idle;
    uint8_t current_index = 0U;
    float target_deg = START_DEG;
    float torque_up[POINT_COUNT] = {};
    float torque_down[POINT_COUNT] = {};
    float torque_avg[POINT_COUNT] = {};
    float friction_est[POINT_COUNT] = {};
    float angle_up_deg[POINT_COUNT] = {};
    float angle_down_deg[POINT_COUNT] = {};
    float imu_avg_deg[POINT_COUNT] = {};

    void Reset()
    {
        state = State::Idle;
        sub_phase_ = SubPhase::Ramp;
        current_index = 0U;
        last_tick_ = 0U;
        phase_start_tick_ = 0U;
        ResetAccumulators();
    }

    /// @brief 每控制周期调用一次。
    /// @return true 表示本周期发生了 Idle<->Active 切换（或异常中断），调用方应重锚定并复位 PID。
    bool Update(bool enable,
                float encoder_rad,
                float torque_nm,
                float imu_pitch_rad,
                uint32_t now_tick)
    {
        aborted_ = false;
        if (!enable)
        {
            if (state == State::Idle)
            {
                return false;
            }
            Reset();
            return true;
        }

        if (!std::isfinite(encoder_rad) || !std::isfinite(torque_nm))
        {
            aborted_ = true;
            Reset();
            return true;
        }

        const float encoder_deg = encoder_rad * kRadToDeg;

        if (state == State::Idle)
        {
            ClearResults();
            state = State::RampToStart;
            sub_phase_ = SubPhase::Ramp;
            current_index = 0U;
            target_deg = std::clamp(encoder_deg, kSafeMinDeg, kSafeMaxDeg);
            last_tick_ = now_tick;
            phase_start_tick_ = now_tick;
            ResetAccumulators();
            return true;
        }

        const uint32_t dt_ms = now_tick - last_tick_;
        last_tick_ = now_tick;
        if (dt_ms > MAX_STEP_GAP_MS)
        {
            aborted_ = true;
            Reset();
            return true;
        }

        const float max_step = RAMP_SPEED_DEG_S * static_cast<float>(dt_ms) * 0.001f;
        const float imu_deg = std::isfinite(imu_pitch_rad) ? (imu_pitch_rad * kRadToDeg) : 0.0f;
        const bool imu_valid = std::isfinite(imu_pitch_rad);

        switch (state)
        {
        case State::RampToStart:
            if (AdvanceRamp(START_DEG, max_step))
            {
                state = State::SweepUp;
                sub_phase_ = SubPhase::Settle;
                current_index = 0U;
                phase_start_tick_ = now_tick;
                ResetAccumulators();
            }
            break;

        case State::SweepUp:
        case State::SweepDown:
        {
            const float point_deg = START_DEG + static_cast<float>(current_index) * STEP_DEG;
            if (sub_phase_ == SubPhase::Ramp)
            {
                if (AdvanceRamp(point_deg, max_step))
                {
                    sub_phase_ = SubPhase::Settle;
                    phase_start_tick_ = now_tick;
                }
            }
            else if (sub_phase_ == SubPhase::Settle)
            {
                target_deg = point_deg;
                if (now_tick - phase_start_tick_ >= SETTLE_MS)
                {
                    sub_phase_ = SubPhase::Sample;
                    phase_start_tick_ = now_tick;
                    ResetAccumulators();
                }
            }
            else
            {
                target_deg = point_deg;
                torque_sum_ += torque_nm;
                angle_sum_ += encoder_deg;
                if (imu_valid)
                {
                    imu_sum_ += imu_deg;
                    ++imu_count_;
                }
                ++sample_count_;

                if (now_tick - phase_start_tick_ >= SAMPLE_MS && sample_count_ > 0U)
                {
                    const float mean_torque = torque_sum_ / static_cast<float>(sample_count_);
                    const float mean_angle = angle_sum_ / static_cast<float>(sample_count_);
                    const float mean_imu = (imu_count_ > 0U) ? (imu_sum_ / static_cast<float>(imu_count_)) : 0.0f;

                    if (state == State::SweepUp)
                    {
                        torque_up[current_index] = mean_torque;
                        angle_up_deg[current_index] = mean_angle;
                        imu_avg_deg[current_index] = mean_imu;
                        imu_up_valid_[current_index] = (imu_count_ > 0U);

                        if (current_index + 1U < POINT_COUNT)
                        {
                            ++current_index;
                            sub_phase_ = SubPhase::Ramp;
                        }
                        else
                        {
                            state = State::SweepDown;
                            sub_phase_ = SubPhase::Settle;
                            phase_start_tick_ = now_tick;
                            ResetAccumulators();
                        }
                    }
                    else
                    {
                        torque_down[current_index] = mean_torque;
                        angle_down_deg[current_index] = mean_angle;
                        torque_avg[current_index] = 0.5f * (torque_up[current_index] + torque_down[current_index]);
                        friction_est[current_index] = 0.5f * std::fabs(torque_up[current_index] - torque_down[current_index]);
                        if (imu_count_ > 0U && imu_up_valid_[current_index])
                        {
                            imu_avg_deg[current_index] = 0.5f * (imu_avg_deg[current_index] + mean_imu);
                        }

                        if (current_index > 0U)
                        {
                            --current_index;
                            sub_phase_ = SubPhase::Ramp;
                        }
                        else
                        {
                            state = State::Done;
                        }
                    }
                }
            }
            break;
        }

        case State::Done:
            target_deg = START_DEG;
            break;

        case State::Idle:
        default:
            break;
        }

        return false;
    }

    bool IsActive() const { return state != State::Idle; }
    bool WasAborted() const { return aborted_; }
    float GetTargetAngleRad() const { return target_deg * kDegToRad; }

private:
    static constexpr float kPi = 3.14159265358979323846f;
    static constexpr float kDegToRad = kPi / 180.0f;
    static constexpr float kRadToDeg = 180.0f / kPi;
    static constexpr float kSafeMinDeg = 34.2f;
    static constexpr float kSafeMaxDeg = 67.9f;

    enum class SubPhase : uint8_t
    {
        Ramp = 0,
        Settle,
        Sample
    };

    void ClearResults()
    {
        for (uint8_t i = 0U; i < POINT_COUNT; ++i)
        {
            torque_up[i] = 0.0f;
            torque_down[i] = 0.0f;
            torque_avg[i] = 0.0f;
            friction_est[i] = 0.0f;
            angle_up_deg[i] = 0.0f;
            angle_down_deg[i] = 0.0f;
            imu_avg_deg[i] = 0.0f;
            imu_up_valid_[i] = false;
        }
    }

    void ResetAccumulators()
    {
        torque_sum_ = 0.0f;
        angle_sum_ = 0.0f;
        imu_sum_ = 0.0f;
        sample_count_ = 0U;
        imu_count_ = 0U;
    }

    bool AdvanceRamp(float goal_deg, float max_step)
    {
        const float diff = goal_deg - target_deg;
        if (std::fabs(diff) <= max_step)
        {
            target_deg = goal_deg;
            return true;
        }
        target_deg += std::clamp(diff, -max_step, max_step);
        return false;
    }

    SubPhase sub_phase_ = SubPhase::Ramp;
    uint32_t last_tick_ = 0U;
    uint32_t phase_start_tick_ = 0U;
    float torque_sum_ = 0.0f;
    float angle_sum_ = 0.0f;
    float imu_sum_ = 0.0f;
    uint32_t sample_count_ = 0U;
    uint32_t imu_count_ = 0U;
    bool imu_up_valid_[POINT_COUNT] = {};
    bool aborted_ = false;
};

#endif // PITCH_TORQUE_SWEEP_HPP
