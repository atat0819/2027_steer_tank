#pragma once

#include "tim.h"
#include <cstdint>

namespace BSP::SERVO
{

struct PwmServoConfig
{
    uint16_t min_pulse_us = 500;
    uint16_t max_pulse_us = 2500;
    uint16_t period_us = 20000;
    float min_angle_deg = 0.0f;
    float max_angle_deg = 180.0f;
    bool invert_direction = false;
};

// 标准 3 线 PWM 数字舵机驱动（默认适配 1 MHz 计数 / 50 Hz 周期，如 TIM1_CH3）。
// PWM 舵机为单向控制，无角度/电流回读，GetTarget*() 仅返回最近一次下发的目标值。
class PwmServo
{
public:
    PwmServo(TIM_HandleTypeDef *htim, uint32_t channel,
             const PwmServoConfig &config = PwmServoConfig{});
    PwmServo(const PwmServo &) = delete;
    PwmServo &operator=(const PwmServo &) = delete;

    // 预装当前目标脉宽（首次调用前为中位脉宽）并启动 PWM 输出。
    bool Start();

    // 限幅并预装指定初始脉宽后启动 PWM 输出，避免上电瞬间脉冲毛刺。
    bool Start(uint16_t initial_pulse_us);

    // 直接设置脉宽（us），自动限幅到 [min_pulse_us, max_pulse_us]；若未启动则自动启动。
    bool SetPulseUs(uint16_t pulse_us);

    // 设置目标角度（°），拒绝 NaN/Inf 并限幅到 [min_angle_deg, max_angle_deg]；若未启动则自动启动。
    bool SetAngle(float angle_deg);

    // 输出中位脉宽 (min_pulse_us + max_pulse_us) / 2。
    bool SetCenter();

    // 仅将通道比较值清零（输出持续低电平释放锁力），不影响同定时器其他通道。
    bool Release();

    // 清零比较值并停止该通道 PWM 输出。
    bool Stop();

    uint16_t GetTargetPulseUs() const;
    float GetTargetAngleDeg() const;
    bool IsStarted() const;
    bool IsReleased() const;
    bool IsConfigValid() const;
    const PwmServoConfig &GetConfig() const;

private:
    bool ApplyPulse(uint16_t clamped_pulse, float target_angle_deg);
    uint16_t ClampPulseUs(uint16_t pulse_us) const;
    uint16_t AngleToPulseUs(float clamped_angle_deg) const;
    float PulseToAngleDeg(uint16_t clamped_pulse_us) const;

    TIM_HandleTypeDef *const htim_;
    const uint32_t channel_;
    const PwmServoConfig config_;
    uint16_t target_pulse_us_ = 0;
    float target_angle_deg_ = 0.0f;
    bool started_ = false;
    bool released_ = true;
};

} // namespace BSP::SERVO
