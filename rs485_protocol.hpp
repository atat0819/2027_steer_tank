#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace BoardLink
{
constexpr unsigned kDbusSize = 18;
constexpr unsigned kVisionSize = 30;
constexpr unsigned kRobotSize = 36;
constexpr unsigned kChassisSize = 66;
constexpr unsigned kGimbalSize = 34;
constexpr uint8_t kImuValid = 1U;
constexpr uint8_t kYawValid = 2U;
constexpr uint8_t kPitchValid = 4U;
constexpr uint8_t kFeedbackAllValid = kImuValid | kYawValid | kPitchValid;
constexpr uint16_t kDataTimeoutMs = 100;
constexpr float kYawForwardDeg = 24.0f;

inline float yawOffsetDeg(float encoder_deg)
{
    if (!isfinite(encoder_deg)) return encoder_deg;
    float offset = fmodf(encoder_deg - kYawForwardDeg, 360.0f);
    if (offset >= 180.0f) offset -= 360.0f;
    if (offset < -180.0f) offset += 360.0f;
    return offset;
}

struct ChassisData
{
    uint8_t dbus[kDbusSize];       // 接收机发来的完整 18 字节，不重新组装。
    uint16_t remote_sequence;      // 每收到一帧有效 DBUS 就递增，防止云台重复解析。
    uint8_t remote_online;
    uint16_t cooling;
    uint16_t heat_limit;
    uint16_t heat_42mm;
    uint8_t referee_online;
    bool yaw_mouse_active;
    uint16_t vision_sequence;      // 只有新的有效 USB 视觉帧才递增。
    uint16_t vision_age_ms;        // 从 USB 接收起计时；0xffff 表示未收到。
    uint8_t vision[kVisionSize];   // 完整 VisionToRobot，包含 SP 与其 CRC。
};

struct GimbalData
{
    uint16_t sequence;             // 相机反馈采样序号。
    uint16_t age_ms;               // 云台任务采样到板间发送的时间。
    uint8_t mode;                  // 本地自瞄请求且云台允许；不依赖视觉先发目标。
    uint8_t valid_flags;           // bit0 IMU、bit1 Yaw、bit2 Pitch。
    float q[4];                   // 相机姿态 [w,x,y,z]。
    float yaw_encoder;            // 相对正前方，rad。
    float pitch_encoder;          // 相对水平，rad。
};

inline uint16_t crc16(const uint8_t *data, unsigned size)
{
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < size; ++i)
    {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc & 1U) ? (crc >> 1) ^ 0x8408U : crc >> 1;
    }
    return crc;
}

inline void put16(uint8_t *data, uint16_t value)
{
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
}

inline uint16_t get16(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
}

// 只检查 DBUS 通道与拨杆范围，实际解析仍由 RemoteController 完成。
inline bool dbusValid(const uint8_t *data)
{
    const unsigned ch0 = (data[0] | (data[1] << 8)) & 0x07ffU;
    const unsigned ch1 = ((data[1] >> 3) | (data[2] << 5)) & 0x07ffU;
    const unsigned ch2 = ((data[2] >> 6) | (data[3] << 2) | (data[4] << 10)) & 0x07ffU;
    const unsigned ch3 = ((data[4] >> 1) | (data[5] << 7)) & 0x07ffU;
    const unsigned s1 = (data[5] >> 6) & 3U;
    const unsigned s2 = (data[5] >> 4) & 3U;
    const unsigned wheel = get16(data + 16);
    return ch0 >= 364U && ch0 <= 1684U && ch1 >= 364U && ch1 <= 1684U &&
           ch2 >= 364U && ch2 <= 1684U && ch3 >= 364U && ch3 <= 1684U &&
           s1 >= 1U && s1 <= 3U && s2 >= 1U && s2 <= 3U &&
           wheel >= 364U && wheel <= 1684U;
}

inline bool dbusKeymouse(const uint8_t *data)
{
    return (data[5] & 0xf0U) == 0xf0U;
}

inline bool dbusYawMouseActive(const uint8_t *data)
{
    return dbusKeymouse(data) && data[13] != 0U;
}

inline bool visionValid(const uint8_t *frame)
{
    static_assert(sizeof(float) == 4, "Vision requires float32");
    if (frame[0] != 'S' || frame[1] != 'P' || frame[2] > 2U ||
        get16(frame + 28) != crc16(frame, 28)) return false;
    for (unsigned i = 0; i < 6; ++i)
    {
        float value;
        memcpy(&value, frame + 4 + 4 * i, 4);
        if (!isfinite(value)) return false;
    }
    return true;
}

// 底盘 -> 云台，66 B：原字段[0..29] + 视觉序号[30..31] + 年龄[32..33]
// + 完整视觉帧[34..63] + CRC[64..65]。
// 字节 20：bit0 遥控在线，bit1 本帧鼠标 X 分配给相机 Yaw。
// 多字节字段均小端；CRC 覆盖前 64 字节，低字节在前。
inline void encodeChassis(uint8_t *frame, const ChassisData &data)
{
    frame[0] = 0x91;
    frame[1] = 0x78;
    memcpy(frame + 2, data.dbus, kDbusSize);
    frame[20] = data.remote_online ? (data.yaw_mouse_active ? 3U : 1U) : 0U;
    frame[21] = data.referee_online;
    put16(frame + 22, data.cooling);
    put16(frame + 24, data.heat_limit);
    put16(frame + 26, data.heat_42mm);
    put16(frame + 28, data.remote_sequence);
    put16(frame + 30, data.vision_sequence);
    put16(frame + 32, data.vision_age_ms);
    memcpy(frame + 34, data.vision, kVisionSize);
    put16(frame + 64, crc16(frame, 64));
}

inline bool decodeChassis(const uint8_t *frame, ChassisData &data)
{
    if (frame[0] != 0x91 || frame[1] != 0x78 ||
        get16(frame + 64) != crc16(frame, 64) ||
        frame[20] > 3U || frame[20] == 2U || frame[21] > 1U)
        return false;

    memcpy(data.dbus, frame + 2, kDbusSize);
    data.remote_online = frame[20] & 1U;
    data.yaw_mouse_active = (frame[20] & 2U) != 0U;
    data.referee_online = frame[21];
    data.cooling = get16(frame + 22);
    data.heat_limit = get16(frame + 24);
    data.heat_42mm = get16(frame + 26);
    data.remote_sequence = get16(frame + 28);
    data.vision_sequence = get16(frame + 30);
    data.vision_age_ms = get16(frame + 32);
    memcpy(data.vision, frame + 34, kVisionSize);
    return true;
}

// 云台 -> 底盘，34 B：78 91 + 采样序号[2] + 年龄[2] + 模式[1] + 有效位[1]
// + 四元数[16] + Yaw[4] + Pitch[4] + CRC[2]。
inline void encodeGimbal(uint8_t *frame, const GimbalData &data)
{
    frame[0] = 0x78;
    frame[1] = 0x91;
    put16(frame + 2, data.sequence);
    put16(frame + 4, data.age_ms);
    frame[6] = data.mode;
    frame[7] = data.valid_flags;
    memcpy(frame + 8, data.q, 16);
    memcpy(frame + 24, &data.yaw_encoder, 4);
    memcpy(frame + 28, &data.pitch_encoder, 4);
    put16(frame + 32, crc16(frame, 32));
}

inline bool decodeGimbal(const uint8_t *frame, GimbalData &data)
{
    if (frame[0] != 0x78 || frame[1] != 0x91 || frame[6] > 1U ||
        frame[7] > kFeedbackAllValid || get16(frame + 32) != crc16(frame, 32))
        return false;
    data.sequence = get16(frame + 2);
    data.age_ms = get16(frame + 4);
    data.mode = frame[6];
    data.valid_flags = frame[7];
    memcpy(data.q, frame + 8, 16);
    memcpy(&data.yaw_encoder, frame + 24, 4);
    memcpy(&data.pitch_encoder, frame + 28, 4);
    for (unsigned i = 0; i < 4; ++i)
        if (!isfinite(data.q[i])) return false;
    if (!isfinite(data.yaw_encoder) || !isfinite(data.pitch_encoder)) return false;
    return true;
}

// 底盘最终组装 RobotToVision，36 B；弹速和发弹次数为用户指定常量。
inline void encodeRobot(uint8_t *frame, const GimbalData &data, uint8_t enemy_color)
{
    frame[0] = 'S'; frame[1] = 'P';
    frame[2] = data.mode;
    frame[3] = enemy_color;
    memcpy(frame + 4, data.q, 16);
    memcpy(frame + 20, &data.yaw_encoder, 4);
    memcpy(frame + 24, &data.pitch_encoder, 4);
    const float bullet_speed = 16.2f;
    memcpy(frame + 28, &bullet_speed, 4);
    put16(frame + 32, 0);
    put16(frame + 34, crc16(frame, 34));
}
}
