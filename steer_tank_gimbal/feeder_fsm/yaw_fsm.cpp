#include "yaw_fsm.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>

void Yaw_FSM::Update_Limits(float pitch_deg)
{
    // 表外沿用最近端点，左右独立插值。
    unsigned i = 1;
    while (i + 1 < std::size(kLimits) && pitch_deg > kLimits[i].pitch_deg)
        ++i;
    const auto &a = kLimits[i - 1];
    const auto &b = kLimits[i];
    const float t = std::clamp((pitch_deg - a.pitch_deg) / (b.pitch_deg - a.pitch_deg), 0.0f, 1.0f);
    // 过渡区从高位软限位线性收至机械中位。低位空间不足时，力矩边界最多收至中位。
    float left = a.left_deg + t * (b.left_deg - a.left_deg) + kLimitMarginDeg;
    float right = a.right_deg + t * (b.right_deg - a.right_deg) - kLimitMarginDeg;
    if (b.pitch_deg == kLockPitchDeg)
    {
        left = (1.0f - t) * (a.left_deg + kLimitMarginDeg) + t * kCenterDeg;
        right = (1.0f - t) * (a.right_deg - kLimitMarginDeg) + t * kCenterDeg;
    }
    min_angle_rad_ = std::min(left, kCenterDeg) * kDegToRad;
    max_angle_rad_ = std::max(right, kCenterDeg) * kDegToRad;
}

void Yaw_FSM::Reset()
{
    mode_ = Mode::Stop;
    target_angle_ = 0.0f;
    force_center_ = false;
}

void Yaw_FSM::Update(const Struct_Yaw_Input &input, float current_angle, uint32_t now_tick)
{
    // 限制单次回中推进使用的时间，避免调度间隔过长造成目标突跳。
    const uint32_t elapsed_ms = std::min(now_tick - last_tick_, uint32_t{20U});
    last_tick_ = now_tick;
    if (!input.enabled || !std::isfinite(input.pitch_deg) || !std::isfinite(current_angle))
    {
        Reset();
        return;
    }

    Update_Limits(input.pitch_deg);

    // Pitch 下降时编码器角增大。记录转向前的极值，慢速移动也能越过抖动死区。
    const bool was_forced = force_center_;
    if (mode_ == Mode::Stop)
        pitch_extreme_deg_ = input.pitch_deg;
    if (input.pitch_deg >= kLockPitchDeg)
        force_center_ = true;
    else if (input.pitch_deg <= kFullPitchDeg)
        force_center_ = false;
    else if (force_center_)
        force_center_ = input.pitch_deg > pitch_extreme_deg_ - kDirectionDeadbandDeg;
    else
        force_center_ = pitch_extreme_deg_ <= kFullPitchDeg ||
                        input.pitch_deg >= pitch_extreme_deg_ + kDirectionDeadbandDeg;
    if (was_forced != force_center_ || input.pitch_deg <= kFullPitchDeg ||
        input.pitch_deg >= kLockPitchDeg)
        pitch_extreme_deg_ = input.pitch_deg;
    else
        pitch_extreme_deg_ = force_center_ ? std::max(pitch_extreme_deg_, input.pitch_deg)
                                          : std::min(pitch_extreme_deg_, input.pitch_deg);

    // 鼠标接管时锚定当前角，然后累加本周期位移。
    if (!force_center_ && input.is_keymouse && input.mouse_active)
    {
        if (mode_ != Mode::Mouse || input.reanchor)
            target_angle_ = current_angle;
        mode_ = Mode::Mouse;
        if (!was_forced)
            target_angle_ += static_cast<float>(input.mouse_delta_x) * kMouseRadPerCount;
    }
    // 正常输入下从停止或鼠标控制进入回中时，以当前角为起点。
    else if (mode_ != Mode::Center)
    {
        mode_ = Mode::Center;
        target_angle_ = current_angle;
    }
    else
    {
        const float step = CENTER_SPEED_RAD_S * static_cast<float>(elapsed_ms) / 1000.0f;
        target_angle_ += std::clamp(kCenterAngleRad - target_angle_, -step, step);
    }
    target_angle_ = input.pitch_deg >= kLockPitchDeg ? kCenterAngleRad :
                    std::clamp(target_angle_, min_angle_rad_, max_angle_rad_);
}

bool Yaw_FSM::Is_Soft_Limit_Active(float current_angle) const
{
    return current_angle <= min_angle_rad_ || current_angle >= max_angle_rad_;
}

float Yaw_FSM::Limit_Torque(float torque_nm, float current_angle) const
{
    // 无目标、反馈无效或力矩无效时输出零；软限位处阻止继续向外的力矩。
    if (!Is_Target_Valid() || !std::isfinite(current_angle) || !std::isfinite(torque_nm) ||
        (current_angle <= min_angle_rad_ && torque_nm < 0.0f) ||
        (current_angle >= max_angle_rad_ && torque_nm > 0.0f))
        return 0.0f;
    return std::clamp(torque_nm, -kMaxTorqueNm, kMaxTorqueNm);
}
