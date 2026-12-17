#include "vision_communication.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern "C" USBD_HandleTypeDef hUsbDeviceHS;

namespace BSP::Vision
{

void VisionCommunicator::GetTarget(BoardLink::ChassisData &data, uint32_t now) const
{
    data.vision_sequence = vision_sequence_;
    const uint32_t vision_age = vision_received_ ? now - vision_tick_ : UINT16_MAX;
    data.vision_age_ms = vision_age < UINT16_MAX ? static_cast<uint16_t>(vision_age) : UINT16_MAX;
    memcpy(data.vision, vision_frame_, BoardLink::kVisionSize);
}

void VisionCommunicator::UpdateFeedback(const BoardLink::GimbalData &feedback)
{
    if (!feedback_received_ || feedback.sequence != camera_feedback_.sequence)
    {
        camera_feedback_ = feedback;
        feedback_tick_ = HAL_GetTick();
        feedback_received_ = true;
        feedback_pending_ = true;
    }
}

void VisionCommunicator::SetEnemyColor(uint8_t color)
{
    enemy_color_ = color;
}

// USB SP 输入是字节流；只保存最新有效目标，不解释载荷中的 C/X 字节。
void VisionCommunicator::ParseUsb(const uint8_t *data, uint32_t size)
{
    if (data == nullptr) return;
    for (uint32_t i = 0; i < size; ++i)
    {
        rx_frame_[rx_size_++] = data[i];
        if (rx_size_ < sizeof(rx_frame_)) continue;
        if (!BoardLink::visionValid(rx_frame_))
        {
            memmove(rx_frame_, rx_frame_ + 1, sizeof(rx_frame_) - 1);
            rx_size_ = sizeof(rx_frame_) - 1;
            continue;
        }
        rx_size_ = 0;
        memcpy(vision_frame_, rx_frame_, sizeof(rx_frame_));
        ++vision_sequence_;
        vision_tick_ = HAL_GetTick();
        vision_received_ = true;
    }
}

void VisionCommunicator::SendUsb()
{
    taskENTER_CRITICAL();
    const uint32_t elapsed = HAL_GetTick() - feedback_tick_;
    auto *cdc = static_cast<USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
    // 年龄同时计入云台等待发送与底盘等待 USB 的时间；忙时不得改写在途缓冲区。
    if (!feedback_received_ || !feedback_pending_ ||
        elapsed >= BoardLink::kDataTimeoutMs ||
        camera_feedback_.age_ms >= BoardLink::kDataTimeoutMs - elapsed ||
        camera_feedback_.valid_flags != BoardLink::kFeedbackAllValid ||
        hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || cdc == nullptr || cdc->TxState != 0)
    {
        taskEXIT_CRITICAL();
        return;
    }
    BoardLink::encodeRobot(tx_frame_, camera_feedback_, enemy_color_);
    if (CDC_Transmit_HS(tx_frame_, sizeof(tx_frame_)) == USBD_OK)
        feedback_pending_ = false;
    taskEXIT_CRITICAL();
}

} // namespace BSP::Vision

BSP::Vision::VisionCommunicator vision_comm;

// 保留 C 语言任务和 USB 回调所用的入口，状态统一由 vision_comm 管理。
void ChassisVision_ParseUsb(const uint8_t *data, uint32_t size)
{
    vision_comm.ParseUsb(data, size);
}

void ChassisVision_SendUsb(void)
{
    vision_comm.SendUsb();
}
