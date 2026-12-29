#ifndef VISION_TARGET_HPP
#define VISION_TARGET_HPP

#include <cstdint>
#include "../../rs485_protocol.hpp"

namespace BSP::Vision
{

// 保存底盘经板间通信转发的视觉目标，供云台任务查询。
class VisionTarget
{
public:
    static constexpr uint8_t MODE_NONE  = 0U;
    static constexpr uint8_t MODE_TRACK = 1U;
    static constexpr uint8_t MODE_FIRE  = 2U;

    struct Snapshot
    {
        float yaw_angle = 0.0f;
        float yaw_velocity = 0.0f;
        float yaw_acceleration = 0.0f;
        float pitch_angle = 0.0f;
        float pitch_velocity = 0.0f;
        float pitch_acceleration = 0.0f;
        uint8_t mode = 0U;
        bool valid = false;
        bool fresh = false;

        bool IsFireCommand() const
        {
            return valid && fresh && mode == MODE_FIRE;
        }
    };

    VisionTarget();

    // 接收底盘转发的完整 SP 帧；age_ms 包含在底盘等待转发的时间。
    void ParseRxData(const uint8_t* data, uint32_t size, uint16_t age_ms = 0);

    float GetPitchAngle() const { return pitch_angle_; } // rad
    float GetYawAngle() const { return yaw_angle_; }     // rad
    float GetPitchVelocity() const { return pitch_velocity_; }         // rad/s
    float GetYawVelocity() const { return yaw_velocity_; }             // rad/s
    float GetPitchAcceleration() const { return pitch_acceleration_; } // rad/s²
    float GetYawAcceleration() const { return yaw_acceleration_; }     // rad/s²
    uint8_t GetMode() const { return mode_; } // 原样保存视觉发送的模式字节
    // 收到过 mode=1/2 的有效帧；执行还需本地输入允许且 IsDataFresh。
    bool IsVisionReady() const { return has_valid_frame_ && mode_ != 0U; }
    bool IsDataFresh() const;
    Snapshot GetSnapshot() const;
    static constexpr uint32_t DATA_TIMEOUT_MS = BoardLink::kDataTimeoutMs;

private:
    static constexpr uint8_t RX_FRAME_SIZE = BoardLink::kVisionSize;
    void AcceptFrame(uint16_t age_ms);

    uint8_t rx_buffer_[RX_FRAME_SIZE];
    uint8_t rx_size_;
    float pitch_angle_;
    float yaw_angle_;
    float pitch_velocity_;
    float yaw_velocity_;
    float pitch_acceleration_;
    float yaw_acceleration_;
    uint8_t mode_;
    bool has_valid_frame_;
    uint32_t last_rx_tick_;
};

} // namespace BSP::Vision

extern BSP::Vision::VisionTarget vision_target;

#endif // VISION_TARGET_HPP
