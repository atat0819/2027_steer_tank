#include "VT03.hpp"
#include <cstring>
#include "main.h"

namespace BSP::IMAGE_REMOTER
{

namespace
{

// 与大疆裁判系统/VT03 官方示例代码一致的 CRC-16/MCRF4XX 查找表（多项式 0x1021 反转 0x8408，初值 0xFFFF）
constexpr uint16_t kCrc16Mcrf4xxTable[256] =
{
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
    0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
    0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
    0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
    0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
    0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
    0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
    0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
    0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
    0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
    0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
    0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
    0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
    0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
    0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
    0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
    0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
    0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
    0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
    0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
    0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
    0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
    0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
    0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
    0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
    0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
    0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
    0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
    0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
    0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
    0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
    0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78,
};

/**
 * @brief 归一化轴值辅助函数：将坐标值归一化到 -1.0 ~ 1.0 范围
 * @param value 原始坐标值（范围约 -660 ~ 660）
 * @param tolerance 容差偏移量，用于修正零点偏移
 * @return 归一化后的浮点值，范围 [-1.0, 1.0]
 */
inline float discreteAxis(int16_t value, int16_t tolerance)
{
    const int16_t corrected_value = static_cast<int16_t>(value - tolerance);
    const float normalized = static_cast<float>(corrected_value) / 660.0f;

    if (normalized > 1.0f)
    {
        return 1.0f;
    }
    if (normalized < -1.0f)
    {
        return -1.0f;
    }
    return normalized;
}

} // namespace

// ============================================================================================================
// 主要逻辑：数据解析与鼠标增量消费
// ============================================================================================================

bool ImageRemoter::parseData(const uint8_t *data)
{
    if (data == nullptr)
    {
        return false;
    }

    if (data[0] != FRAME_HEADER_1 || data[1] != FRAME_HEADER_2)
    {
        return false;
    }

    if (!verifyCrc16(data, PROTOCOL_LENGTH))
    {
        ++crc_error_count_;
        return false;
    }

    // 校验通过后更新时间戳与有效帧计数
    updateTimestamp();
    ++valid_frame_count_;

    // 摇杆通道（11 位）与开关/按键/拨轮数据
    channels_.ch0 = mapChannelValue(extractBits(data, 16, 11));     // 右摇杆水平
    channels_.ch1 = mapChannelValue(extractBits(data, 27, 11));     // 右摇杆竖直
    channels_.ch2 = mapChannelValue(extractBits(data, 38, 11));     // 左摇杆竖直
    channels_.ch3 = mapChannelValue(extractBits(data, 49, 11));     // 左摇杆水平
    channels_.mode_sw = static_cast<uint8_t>(extractBits(data, 60, 2));

    buttons_.pause = static_cast<uint8_t>(extractBits(data, 62, 1));
    buttons_.fn_l = static_cast<uint8_t>(extractBits(data, 63, 1));
    buttons_.fn_r = static_cast<uint8_t>(extractBits(data, 64, 1));
    channels_.scroll = mapChannelValue(extractBits(data, 65, 11));  // 拨轮
    buttons_.trigger = static_cast<uint8_t>(extractBits(data, 76, 1));
    // bits 77..79 为保留位

    // 摇杆原始坐标（以中值 1024 为中心，范围 -660~660）
    // 注意：VT03/VT13 中 ch2 为左摇杆竖直，ch3 为左摇杆水平
    coordinates_.right_stick_x = static_cast<int16_t>(DeadzoneCompensation(static_cast<float>(channels_.ch0 - CHANNEL_VALUE_MID)));
    coordinates_.right_stick_y = static_cast<int16_t>(DeadzoneCompensation(static_cast<float>(channels_.ch1 - CHANNEL_VALUE_MID)));
    coordinates_.left_stick_y = static_cast<int16_t>(DeadzoneCompensation(static_cast<float>(channels_.ch2 - CHANNEL_VALUE_MID)));
    coordinates_.left_stick_x = static_cast<int16_t>(DeadzoneCompensation(static_cast<float>(channels_.ch3 - CHANNEL_VALUE_MID)));
    coordinates_.scroll = static_cast<int16_t>(DeadzoneCompensation(static_cast<float>(channels_.scroll - CHANNEL_VALUE_MID)));

    // 摇杆归一化位置（-1.0 ~ 1.0）
    stick_position_.left_x = discreteAxis(coordinates_.left_stick_x, 0);
    stick_position_.left_y = discreteAxis(coordinates_.left_stick_y, 0);
    stick_position_.right_x = discreteAxis(coordinates_.right_stick_x, 0);
    stick_position_.right_y = discreteAxis(coordinates_.right_stick_y, 0);
    stick_position_.scroll = discreteAxis(coordinates_.scroll, 0);

    // 鼠标数据（byte 10~15 为有符号 16 位速度，byte 16 低 6 位为左/右/中键）
    mouse_.x = extract16Bits(data[10], data[11]);
    mouse_.y = extract16Bits(data[12], data[13]);
    mouse_.z = extract16Bits(data[14], data[15]);
    mouse_.left = extractBits(data, 128, 2) != 0U ? 1U : 0U;
    mouse_.right = extractBits(data, 130, 2) != 0U ? 1U : 0U;
    mouse_.middle = extractBits(data, 132, 2) != 0U ? 1U : 0U;
    // bits 134..135 为保留位

    // 鼠标 X/Y 是每帧有符号位移，按收到的图传帧累计
    pending_mouse_x_ = pending_mouse_x_ + static_cast<int32_t>(mouse_.x);
    pending_mouse_y_ = pending_mouse_y_ + static_cast<int32_t>(mouse_.y);

    // 键盘数据（byte 17~18，16 位按键掩码）
    keyboard_ = extractU16Bits(data[17], data[18]);

    return true;
}

bool ImageRemoter::parseData(const uint8_t *data, uint16_t size)
{
    if (data == nullptr || size == 0U)
    {
        return false;
    }

    bool parsed = false;

    for (uint16_t i = 0; i < size; ++i)
    {
        rx_buffer_[rx_size_++] = data[i];

        while (rx_size_ >= 2U)
        {
            if (rx_buffer_[0] == FRAME_HEADER_1 && rx_buffer_[1] == FRAME_HEADER_2)
            {
                if (rx_size_ < PROTOCOL_LENGTH)
                {
                    break;
                }

                if (parseData(rx_buffer_))
                {
                    parsed = true;
                    rx_size_ = 0U;
                    break;
                }
            }

            // 错位或伪帧头导致 CRC 失败：滑移 1 字节重新寻找帧头
            --rx_size_;
            std::memmove(rx_buffer_, rx_buffer_ + 1, rx_size_);
        }
    }

    return parsed;
}

void ImageRemoter::resetReceiveBuffer()
{
    rx_size_ = 0U;
}

void ImageRemoter::ConsumeMouseDelta(int32_t &x, int32_t &y)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    x = pending_mouse_x_;
    y = pending_mouse_y_;
    pending_mouse_x_ = 0;
    pending_mouse_y_ = 0;

    if (primask == 0U)
    {
        __enable_irq();
    }
}

// ============================================================================================================
// CRC-16 计算与校验
// ============================================================================================================

uint16_t ImageRemoter::calcCrc16Mcrf4xx(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    if (data == nullptr)
    {
        return crc;
    }

    for (uint16_t i = 0; i < length; ++i)
    {
        crc = static_cast<uint16_t>(crc >> 8) ^ kCrc16Mcrf4xxTable[(crc ^ data[i]) & 0x00FFU];
    }

    return crc;
}

uint16_t ImageRemoter::calcCrc16CcittFalse(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    if (data == nullptr)
    {
        return crc;
    }

    for (uint16_t i = 0; i < length; ++i)
    {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
        for (uint8_t bit = 0; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }

    return crc;
}

bool ImageRemoter::verifyCrc16(const uint8_t *frame, uint16_t length) const
{
    if (frame == nullptr || length <= 2U)
    {
        return false;
    }

    const uint16_t expected = (crc_mode_ == CrcMode::MCRF4XX)
                                  ? calcCrc16Mcrf4xx(frame, static_cast<uint16_t>(length - 2U))
                                  : calcCrc16CcittFalse(frame, static_cast<uint16_t>(length - 2U));

    const uint16_t received = extractU16Bits(frame[length - 2U], frame[length - 1U]);
    return expected == received;
}

// ============================================================================================================
// 内部辅助函数：按位/字节提取与通道限幅
// ============================================================================================================

uint16_t ImageRemoter::extractBits(const uint8_t *data, uint32_t startBit, uint8_t length) const
{
    uint16_t result = 0;
    uint32_t currentByte = startBit / 8U;
    uint8_t bitOffset = static_cast<uint8_t>(startBit % 8U);

    for (uint8_t i = 0; i < length; ++i)
    {
        const uint16_t currentBit = static_cast<uint16_t>((data[currentByte] >> bitOffset) & 0x01U);
        result |= static_cast<uint16_t>(currentBit << i);

        ++bitOffset;
        if (bitOffset == 8U)
        {
            bitOffset = 0;
            ++currentByte;
        }
    }

    return result;
}

int16_t ImageRemoter::extract16Bits(uint8_t low_byte, uint8_t high_byte) const
{
    return static_cast<int16_t>(extractU16Bits(low_byte, high_byte));
}

uint16_t ImageRemoter::extractU16Bits(uint8_t low_byte, uint8_t high_byte) const
{
    return static_cast<uint16_t>(static_cast<uint16_t>(low_byte) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(high_byte) << 8));
}

int16_t ImageRemoter::mapChannelValue(uint16_t value) const
{
    return std::min(std::max(static_cast<int16_t>(value),
                             static_cast<int16_t>(CHANNEL_VALUE_MIN)),
                    static_cast<int16_t>(CHANNEL_VALUE_MAX));
}

} // namespace BSP::IMAGE_REMOTER
