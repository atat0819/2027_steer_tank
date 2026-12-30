#include "gantry_fsm.hpp"
#include <algorithm>

void GantryFSM::Update(bool z, bool x, bool enabled, float angle0_deg, float angle1_deg, bool fast)
{
    state_ = State::Stop;
    sync_correction_rpm_ = 0.0f;
    if (!enabled) return;
    if (!sync_origin_recorded_)
    {
        sync_origin_deg_[0] = angle0_deg;
        sync_origin_deg_[1] = angle1_deg;
        sync_origin_recorded_ = true;
    }
    if (z == x) return;
    speed_rpm_ = fast ? fast_speed_rpm_ : fast_speed_rpm_ * GantryTuning::FINE_SPEED_RATIO;
    state_ = z ? State::Forward : State::Reverse;

    // 始终在同一个机械正方向下比较位移，换向时不改变角差的符号定义。
    float error_deg = motor_direction_[0] * (angle0_deg - sync_origin_deg_[0]) -
                      motor_direction_[1] * (angle1_deg - sync_origin_deg_[1]);
    if (error_deg > GantryTuning::SYNC_DEADZONE_DEG)
        error_deg -= GantryTuning::SYNC_DEADZONE_DEG;
    else if (error_deg < -GantryTuning::SYNC_DEADZONE_DEG)
        error_deg += GantryTuning::SYNC_DEADZONE_DEG;
    else
        return;

    const float limit_rpm = speed_rpm_ * GantryTuning::SYNC_MAX_SPEED_RATIO;
    sync_correction_rpm_ = std::clamp(sync_kp_ * error_deg, -limit_rpm, limit_rpm);
}

float GantryFSM::TargetSpeed(uint8_t index) const
{
    if (index >= 2 || state_ == State::Stop) return 0.0f;
    const float direction = state_ == State::Forward ? 1.0f : -1.0f;
    const float correction = index == 0 ? -sync_correction_rpm_ : sync_correction_rpm_;
    return motor_direction_[index] * (direction * speed_rpm_ + correction);
}
