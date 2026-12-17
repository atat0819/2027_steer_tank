#pragma once
#include "../vision_usb.h"
#include "../../../rs485_protocol.hpp"

namespace BSP::Vision
{

class VisionCommunicator
{
public:
    void ParseUsb(const uint8_t *data, uint32_t size);
    void SendUsb();

    // 板间模块在原有临界区内读取目标，保留 USB 接收起算的数据年龄。
    void GetTarget(BoardLink::ChassisData &data, uint32_t now) const;
    // USART3 接收回调交付已校验的相机反馈，供 USB 组包发送。
    void UpdateFeedback(const BoardLink::GimbalData &data);
    // 调用方在更新裁判数据的临界区内同步敌方颜色。
    void SetEnemyColor(uint8_t color);

private:
    uint8_t rx_frame_[BoardLink::kVisionSize] = {};
    unsigned rx_size_ = 0;
    uint8_t vision_frame_[BoardLink::kVisionSize] = {};
    uint16_t vision_sequence_ = 0;
    uint32_t vision_tick_ = 0;
    bool vision_received_ = false;
    uint8_t enemy_color_ = 0;
    BoardLink::GimbalData camera_feedback_ = {};
    uint32_t feedback_tick_ = 0;
    bool feedback_received_ = false;
    bool feedback_pending_ = false;
    uint8_t tx_frame_[BoardLink::kRobotSize] = {};
};

} // namespace BSP::Vision

extern BSP::Vision::VisionCommunicator vision_comm;
