# PWM 舵机驱动（Servo_PWM）

`PwmServo.hpp` 声明配置结构体与控制类，`PwmServo.cpp` 实现脉宽/角度映射、限幅与 HAL 定时器 PWM 输出；两文件已加入 Keil 的 `Bsp` 分组。

## 硬件与定时器假设

- 默认按 **`TIM1_CH3`（`PE13`）** 的 CubeMX 配置设计：`TIM1` 时钟 240 MHz，`Prescaler = 240 - 1`（计数频率 `1 MHz`，即 `1 tick = 1 us`），`Period = 20000 - 1`（周期 `20 ms` / `50 Hz`）。
- 如改用其他定时器或通道，请保持定时器计数分辨率为 `1 us`（即 `PSC = 定时器时钟(MHz) - 1`），并按实际 `ARR + 1` 同步配置 `PwmServoConfig::period_us`。

## 基本用法

```cpp
#include "../user/core/BSP/Servo_PWM/PwmServo.hpp"

// 默认 0~180° 映射对应 500~2500 us，50 Hz
BSP::SERVO::PwmServo pwm_servo(&htim1, TIM_CHANNEL_3);

// 自定义 270° 舵机或反向映射示例：
// BSP::SERVO::PwmServoConfig cfg{500, 2500, 20000, 0.0f, 270.0f, false};
// BSP::SERVO::PwmServo pwm_servo(&htim1, TIM_CHANNEL_3, cfg);

pwm_servo.Start();        // 预装中位脉宽 (1500 us) 并启动 PWM
pwm_servo.SetAngle(90.0f);
pwm_servo.SetPulseUs(1800);
pwm_servo.Release();      // CCR 清零释放锁力（持续低电平，不影响同定时器其他通道）
pwm_servo.Stop();         // 停止该通道 PWM 输出
```

## 注意事项（参考华馨京 PWM 舵机文档）

- **无角度回读**：标准 3 线 PWM 舵机为单向控制，不支持位置/电流/温度回读；`GetTargetAngleDeg()` 与 `GetTargetPulseUs()` 仅返回最近一次成功下发的目标值。
- **堵转保护**：支持该功能的数字舵机在持续堵转 `>= 1 s` 后会自动降至约 30% 输出功率，外力解除并收到有效控制信号后可自动归位恢复。
- **大扭矩舵机供电**：板载排针的 5V 供电带载能力有限，大功率/大扭矩舵机建议外接独立电源并在电源端并联 100 uF~470 uF 电容，主控板排针只接**信号线 + 共地（GND）**，不要将外部电源正极反灌入板载 5V。
