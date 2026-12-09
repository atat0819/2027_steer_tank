#include "image_yaw_fsm.hpp"
#include <algorithm>
#include <cmath>

using namespace ImageYawConfig;

namespace {
float WrapYaw(float angle)
{
    return std::remainder(angle, 6.28318530718f);
}
}

void Class_Image_Yaw_FSM::Init(uint32_t now)
{
    Class_FSM::Init(IMAGE_YAW_STATE_COUNT, IMAGE_YAW_DISABLED);
    ready_ = false;
    relative_rad_ = target_angle_rad_ = 0;
    control_tick_ = now;
}

void Class_Image_Yaw_FSM::Update(const ImageYawInput &input)
{
    const float dt = std::min((input.tick - control_tick_) * 0.001f, 0.02f);
    control_tick_ = input.tick;
    relative_rad_ = WrapYaw(ENCODER_DIRECTION * (input.motor_angle_rad - HOME_RAD));
    const float motor_speed = ENCODER_DIRECTION * input.motor_speed_rad_s;
    const bool finite_motor = std::isfinite(relative_rad_) && std::isfinite(motor_speed);
    const bool finite_imu = std::isfinite(input.world_yaw_rad) && std::isfinite(input.world_speed_rad_s);
    const float max_speed = input.max_speed_rad_s;
    const bool allowed = input.enabled && std::isfinite(max_speed) && max_speed > 0;
    ready_ = allowed && input.motor_enabled && finite_motor && input.imu_online && finite_imu;
    const bool control_allowed = allowed && finite_motor && !(input.gyro && !ready_);
    const Enum_Image_Yaw_State next = !control_allowed || !input.motor_enabled
        ? IMAGE_YAW_DISABLED : input.gyro ? IMAGE_YAW_WORLD_CONTROL : IMAGE_YAW_HOME_HOLD;

    if (next != Get_State())
    {
        Set_Status(next);
        if (next == IMAGE_YAW_WORLD_CONTROL) target_angle_rad_ = input.world_yaw_rad;
    }
    if (next == IMAGE_YAW_DISABLED)
    {
        target_angle_rad_ = 0;
        return;
    }
    if (next == IMAGE_YAW_WORLD_CONTROL)
    {
        const float mouse_rate = std::abs(static_cast<int>(input.mouse_x)) <= 6 ? 0.0f :
            std::clamp(input.mouse_x * MOUSE_RAD_S_PER_COUNT, -max_speed, max_speed);
        target_angle_rad_ = WrapYaw(target_angle_rad_ + mouse_rate * dt);
    }
    else
    {
        target_angle_rad_ = 0; // 非小陀螺：回正并保持车头方向。
    }
}
