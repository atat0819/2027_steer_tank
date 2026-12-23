#include "PwmServo.hpp"
#include <cmath>

namespace BSP::SERVO
{

PwmServo::PwmServo(TIM_HandleTypeDef *htim, uint32_t channel,
                   const PwmServoConfig &config)
    : htim_(htim), channel_(channel), config_(config)
{
    if (IsConfigValid())
    {
        target_pulse_us_ = static_cast<uint16_t>(
            (static_cast<uint32_t>(config_.min_pulse_us) + config_.max_pulse_us) / 2U);
        target_angle_deg_ = 0.5f * (config_.min_angle_deg + config_.max_angle_deg);
    }
}

bool PwmServo::IsConfigValid() const
{
    return htim_ != nullptr &&
           config_.min_pulse_us < config_.max_pulse_us &&
           config_.max_pulse_us < config_.period_us &&
           std::isfinite(config_.min_angle_deg) &&
           std::isfinite(config_.max_angle_deg) &&
           config_.min_angle_deg < config_.max_angle_deg;
}

bool PwmServo::Start()
{
    if (!IsConfigValid())
    {
        return false;
    }
    return ApplyPulse(target_pulse_us_, target_angle_deg_);
}

bool PwmServo::Start(uint16_t initial_pulse_us)
{
    if (!IsConfigValid())
    {
        return false;
    }
    const uint16_t clamped_pulse = ClampPulseUs(initial_pulse_us);
    return ApplyPulse(clamped_pulse, PulseToAngleDeg(clamped_pulse));
}

bool PwmServo::SetPulseUs(uint16_t pulse_us)
{
    if (!IsConfigValid())
    {
        return false;
    }
    const uint16_t clamped_pulse = ClampPulseUs(pulse_us);
    return ApplyPulse(clamped_pulse, PulseToAngleDeg(clamped_pulse));
}

bool PwmServo::SetAngle(float angle_deg)
{
    if (!IsConfigValid() || !std::isfinite(angle_deg))
    {
        return false;
    }
    float clamped_angle = angle_deg;
    if (clamped_angle < config_.min_angle_deg)
    {
        clamped_angle = config_.min_angle_deg;
    }
    else if (clamped_angle > config_.max_angle_deg)
    {
        clamped_angle = config_.max_angle_deg;
    }
    const uint16_t pulse_us = AngleToPulseUs(clamped_angle);
    return ApplyPulse(pulse_us, clamped_angle);
}

bool PwmServo::SetCenter()
{
    if (!IsConfigValid())
    {
        return false;
    }
    const uint16_t center_pulse = static_cast<uint16_t>(
        (static_cast<uint32_t>(config_.min_pulse_us) + config_.max_pulse_us) / 2U);
    return SetPulseUs(center_pulse);
}

bool PwmServo::Release()
{
    if (htim_ == nullptr)
    {
        return false;
    }
    // 将比较寄存器清零仅使当前通道输出持续低电平，不会停掉同定时器上的其他通道。
    __HAL_TIM_SET_COMPARE(htim_, channel_, 0U);
    released_ = true;
    return true;
}

bool PwmServo::Stop()
{
    if (htim_ == nullptr)
    {
        return false;
    }
    __HAL_TIM_SET_COMPARE(htim_, channel_, 0U);
    if (HAL_TIM_PWM_Stop(htim_, channel_) != HAL_OK)
    {
        return false;
    }
    started_ = false;
    released_ = true;
    return true;
}

uint16_t PwmServo::GetTargetPulseUs() const
{
    return target_pulse_us_;
}

float PwmServo::GetTargetAngleDeg() const
{
    return target_angle_deg_;
}

bool PwmServo::IsStarted() const
{
    return started_;
}

bool PwmServo::IsReleased() const
{
    return released_;
}

const PwmServoConfig &PwmServo::GetConfig() const
{
    return config_;
}

bool PwmServo::ApplyPulse(uint16_t clamped_pulse, float target_angle_deg)
{
    // 首次启动前先写入 CCR，确保第一个有效脉冲即目标脉宽，避免上电误甩角。
    __HAL_TIM_SET_COMPARE(htim_, channel_, clamped_pulse);
    if (!started_)
    {
        if (HAL_TIM_PWM_Start(htim_, channel_) != HAL_OK)
        {
            return false;
        }
        started_ = true;
    }
    target_pulse_us_ = clamped_pulse;
    target_angle_deg_ = target_angle_deg;
    released_ = false;
    return true;
}

uint16_t PwmServo::ClampPulseUs(uint16_t pulse_us) const
{
    if (pulse_us < config_.min_pulse_us)
    {
        return config_.min_pulse_us;
    }
    if (pulse_us > config_.max_pulse_us)
    {
        return config_.max_pulse_us;
    }
    return pulse_us;
}

uint16_t PwmServo::AngleToPulseUs(float clamped_angle_deg) const
{
    const float angle_span = config_.max_angle_deg - config_.min_angle_deg;
    float ratio = (clamped_angle_deg - config_.min_angle_deg) / angle_span;
    if (config_.invert_direction)
    {
        ratio = 1.0f - ratio;
    }
    const uint32_t pulse_span =
        static_cast<uint32_t>(config_.max_pulse_us - config_.min_pulse_us);
    const float raw_pulse =
        static_cast<float>(config_.min_pulse_us) + ratio * static_cast<float>(pulse_span);
    return ClampPulseUs(static_cast<uint16_t>(raw_pulse + 0.5f));
}

float PwmServo::PulseToAngleDeg(uint16_t clamped_pulse_us) const
{
    const uint32_t pulse_span =
        static_cast<uint32_t>(config_.max_pulse_us - config_.min_pulse_us);
    float ratio = static_cast<float>(clamped_pulse_us - config_.min_pulse_us) /
                  static_cast<float>(pulse_span);
    if (config_.invert_direction)
    {
        ratio = 1.0f - ratio;
    }
    return config_.min_angle_deg + ratio * (config_.max_angle_deg - config_.min_angle_deg);
}

} // namespace BSP::SERVO
