#include "FashionStarServo_uart.hpp"
#include "../../HAL/UART/uart_hal.hpp"
#include <cstring>

namespace BSP::SERVO
{

FashionStarServo::FashionStarServo(HAL::UART::IUartDevice &uart, uint8_t servo_id)
    : uart_(uart), servo_id_(servo_id)
{
}

bool FashionStarServo::RequestAngle()
{
    return Send(0x0A, &servo_id_, 1);
}

bool FashionStarServo::SetAngle(float angle_deg, uint16_t time_ms, uint16_t power_mw)
{
    if (!(angle_deg >= -180.0f && angle_deg <= 180.0f))
    {
        return false;
    }
    const int16_t position = static_cast<int16_t>(angle_deg * 10.0f +
                                                 (angle_deg >= 0.0f ? 0.5f : -0.5f));
    const uint16_t raw = static_cast<uint16_t>(position);
    const uint8_t content[] = {
        servo_id_, static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8),
        static_cast<uint8_t>(time_ms), static_cast<uint8_t>(time_ms >> 8),
        static_cast<uint8_t>(power_mw), static_cast<uint8_t>(power_mw >> 8)};
    return Send(0x08, content, sizeof(content));
}

bool FashionStarServo::Release()
{
    const uint8_t content[] = {servo_id_, 0x10, 0x00, 0x00};
    return Send(0x18, content, sizeof(content));
}

bool FashionStarServo::GetAngle(float &angle_deg) const
{
    if (!angle_received_)
    {
        return false;
    }
    const uint32_t timestamp = angle_tick_;
    const int16_t position = angle_raw_;
    if (HAL_GetTick() - timestamp > FEEDBACK_TIMEOUT_MS)
    {
        return false;
    }
    angle_deg = static_cast<float>(position) * 0.1f;
    return true;
}

void FashionStarServo::DataUpdate(const uint8_t *data, uint16_t size)
{
    for (uint16_t i = 0; i < size; ++i)
    {
        if (rx_size_ == sizeof(rx_))
        {
            std::memmove(rx_, rx_ + 1, sizeof(rx_) - 1);
            --rx_size_;
        }
        rx_[rx_size_++] = data[i];
        if (rx_size_ != sizeof(rx_) || rx_[0] != 0x05 || rx_[1] != 0x1C ||
            rx_[2] != 0x0A || rx_[3] != 3 || rx_[4] != servo_id_)
        {
            continue;
        }
        uint8_t checksum = 0;
        for (unsigned j = 0; j < sizeof(rx_) - 1; ++j)
        {
            checksum = static_cast<uint8_t>(checksum + rx_[j]);
        }
        const uint16_t raw = static_cast<uint16_t>(rx_[5] | (rx_[6] << 8));
        const int16_t position = static_cast<int16_t>(raw);
        if (checksum != rx_[7] || position < -1800 || position > 1800)
        {
            continue;
        }
        angle_raw_ = position;
        angle_tick_ = HAL_GetTick();
        angle_received_ = true;
        query_pending_ = false;
        rx_size_ = 0;
    }
}

void FashionStarServo::ResetReceiveBuffer()
{
    rx_size_ = 0;
}

bool FashionStarServo::Send(uint8_t command, const uint8_t *content, uint8_t length)
{
    if (servo_id_ == 0xFF)
    {
        return false;
    }
    auto &uart = uart_;
    // 保护“检查DMA状态、填包、启动发送”，避免其他任务覆盖发送缓冲区。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    if (uart.get_handle()->gState != HAL_UART_STATE_READY ||
        (tx_started_ && now - last_tx_tick_ < COMMAND_INTERVAL_MS) ||
        (command != 0x18 && query_pending_ && now - query_tick_ < FEEDBACK_TIMEOUT_MS))
    {
        __set_PRIMASK(mask);
        return false;
    }
    if (command == 0x0A && query_pending_)
    {
        // 上次查询已超时：本轮让出发送机会，避免周期查询饿死运动请求。
        query_pending_ = false;
        __set_PRIMASK(mask);
        return false;
    }
    tx_[0] = 0x12;
    tx_[1] = 0x4C;
    tx_[2] = command;
    tx_[3] = length;
    std::memcpy(tx_ + 4, content, length);
    uint8_t checksum = 0;
    for (unsigned i = 0; i < 4U + length; ++i)
    {
        checksum = static_cast<uint8_t>(checksum + tx_[i]);
    }
    tx_[4U + length] = checksum;
    HAL::UART::Data data{tx_, static_cast<uint16_t>(5U + length)};
    const bool sent = uart.transmit_dma(data);
    if (sent)
    {
        tx_started_ = true;
        last_tx_tick_ = now;
        query_pending_ = command == 0x0A;
        query_tick_ = now;
    }
    __set_PRIMASK(mask);
    return sent;
}

} // namespace BSP::SERVO
