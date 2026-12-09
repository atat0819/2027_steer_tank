#pragma once

#include <cstdint>

namespace HAL::UART
{
class IUartDevice;
}

namespace BSP::SERVO
{

// RA8-U35H-M + UC-01。串口由构造参数指定，角度沿用舵机配置的原点。
class FashionStarServo
{
public:
    FashionStarServo(HAL::UART::IUartDevice &uart, uint8_t servo_id);
    FashionStarServo(const FashionStarServo &) = delete;
    FashionStarServo &operator=(const FashionStarServo &) = delete;

    // 异步请求绝对角度；实际结果由 DataUpdate() 接收、GetAngle() 读取。
    bool RequestAngle();

    // 目标为绝对角度（°），时间为 ms，功率为 mW。
    // power_mw=0 表示使用舵机功率保护阈值，不表示关闭输出。
    // 返回 true 仅表示已启动发送；实际到位情况需要读取角度确认。
    bool SetAngle(float angle_deg, uint16_t time_ms, uint16_t power_mw = 0);

    // 停止运动并释放锁力；优先于查询等待，但不覆盖正在DMA发送的缓冲区。
    bool Release();

    // 未收到有效回包或反馈超过100 ms时返回 false，不改写输出参数。
    bool GetAngle(float &angle_deg) const;

    // 单圈角度响应固定8字节；滑动窗口处理噪声、回显、拆帧及粘帧。
    void DataUpdate(const uint8_t *data, uint16_t size);

    void ResetReceiveBuffer();

private:
    static constexpr uint32_t COMMAND_INTERVAL_MS = 10;
    static constexpr uint32_t FEEDBACK_TIMEOUT_MS = 100;

    bool Send(uint8_t command, const uint8_t *content, uint8_t length);

    HAL::UART::IUartDevice &uart_;
    const uint8_t servo_id_;
    uint8_t tx_[12] = {};
    uint8_t rx_[8] = {};
    uint8_t rx_size_ = 0;
    bool tx_started_ = false;
    uint32_t last_tx_tick_ = 0;
    uint32_t query_tick_ = 0;
    volatile bool query_pending_ = false;
    volatile int16_t angle_raw_ = 0;
    volatile uint32_t angle_tick_ = 0;
    volatile bool angle_received_ = false;
};

} // namespace BSP::SERVO
