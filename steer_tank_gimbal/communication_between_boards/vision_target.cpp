#include "vision_target.hpp"
#include "main.h"
#include <cmath>
#include <cstring>

namespace BSP::Vision
{

static_assert(sizeof(float) == 4, "Vision protocol requires 32-bit float");

VisionTarget::VisionTarget()
    : rx_size_(0), pitch_angle_(0.0f), yaw_angle_(0.0f),
      pitch_velocity_(0.0f), yaw_velocity_(0.0f),
      pitch_acceleration_(0.0f), yaw_acceleration_(0.0f), mode_(0),
      has_valid_frame_(false), last_rx_tick_(0)
{
    memset(rx_buffer_, 0, sizeof(rx_buffer_));
}

void VisionTarget::AcceptFrame(uint16_t age_ms)
{
    float yaw, yaw_velocity, yaw_acceleration;
    float pitch, pitch_velocity, pitch_acceleration;
    memcpy(&yaw, rx_buffer_ + 4, 4);
    memcpy(&yaw_velocity, rx_buffer_ + 8, 4);
    memcpy(&yaw_acceleration, rx_buffer_ + 12, 4);
    memcpy(&pitch, rx_buffer_ + 16, 4);
    memcpy(&pitch_velocity, rx_buffer_ + 20, 4);
    memcpy(&pitch_acceleration, rx_buffer_ + 24, 4);

    yaw_angle_ = yaw;
    yaw_velocity_ = yaw_velocity;
    yaw_acceleration_ = yaw_acceleration;
    pitch_angle_ = pitch;
    pitch_velocity_ = pitch_velocity;
    pitch_acceleration_ = pitch_acceleration;
    mode_ = rx_buffer_[2];
    last_rx_tick_ = HAL_GetTick() - age_ms;
    has_valid_frame_ = true;
}

void VisionTarget::ParseRxData(const uint8_t* data, uint32_t size, uint16_t age_ms)
{
    if (data == nullptr || age_ms >= DATA_TIMEOUT_MS) return;
    for (uint32_t i = 0; i < size; ++i)
    {
        rx_buffer_[rx_size_++] = data[i];
        while (rx_size_ >= 1 && rx_buffer_[0] != 'S')
            memmove(rx_buffer_, rx_buffer_ + 1, --rx_size_);
        while (rx_size_ >= 2 && rx_buffer_[1] != 'P')
        {
            memmove(rx_buffer_, rx_buffer_ + 1, --rx_size_);
            while (rx_size_ >= 1 && rx_buffer_[0] != 'S')
                memmove(rx_buffer_, rx_buffer_ + 1, --rx_size_);
        }
        if (rx_size_ == RX_FRAME_SIZE)
        {
            if (BoardLink::visionValid(rx_buffer_))
            {
                AcceptFrame(age_ms);
                rx_size_ = 0;
            }
            else
            {
                memmove(rx_buffer_, rx_buffer_ + 1, --rx_size_);
            }
        }
    }
}

bool VisionTarget::IsDataFresh() const
{
    return has_valid_frame_ && (HAL_GetTick() - last_rx_tick_) < DATA_TIMEOUT_MS;
}

VisionTarget::Snapshot VisionTarget::GetSnapshot() const
{
    Snapshot s{};
    s.yaw_angle = yaw_angle_;
    s.yaw_velocity = yaw_velocity_;
    s.yaw_acceleration = yaw_acceleration_;
    s.pitch_angle = pitch_angle_;
    s.pitch_velocity = pitch_velocity_;
    s.pitch_acceleration = pitch_acceleration_;
    s.mode = mode_;
    s.valid = IsVisionReady() &&
              std::isfinite(yaw_angle_) && std::isfinite(yaw_velocity_) &&
              std::isfinite(yaw_acceleration_) &&
              std::isfinite(pitch_angle_) && std::isfinite(pitch_velocity_) &&
              std::isfinite(pitch_acceleration_);
    s.fresh = IsDataFresh();
    return s;
}

} // namespace BSP::Vision

BSP::Vision::VisionTarget vision_target;
