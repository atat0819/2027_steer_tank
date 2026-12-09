#ifndef VT03_HPP
#define VT03_HPP

#pragma once

// =======================================================================================================
// 头文件包含
// =======================================================================================================
#include "../user/core/BSP/Common/StateWatch/state_watch.hpp"
#include "../user/core/BSP/Common/StateWatch/buzzer_manager.hpp"
#include <stdint.h>
#include <cmath>
#include <algorithm>

#define VT03_LIB_VERSION "v1.0.0"

namespace BSP::IMAGE_REMOTER
{

    // 图传遥控器控制器，解析 VT03 & VT13 21 字节图传遥控数据并提供与 DT7 对齐的访问接口
    class ImageRemoter
    {
    public:
        static constexpr uint8_t FRAME_HEADER_1 = 0xA9;      // 固定帧头 1
        static constexpr uint8_t FRAME_HEADER_2 = 0x53;      // 固定帧头 2
        static constexpr uint8_t PROTOCOL_LENGTH = 21;       // 协议固定帧长（21 字节）
        static constexpr uint16_t CHANNEL_VALUE_MAX = 1684;  // 通道最大值
        static constexpr uint16_t CHANNEL_VALUE_MID = 1024;  // 通道中值
        static constexpr uint16_t CHANNEL_VALUE_MIN = 364;   // 通道最小值

        // 通道数据（摇杆、拨轮与挡位开关）
        struct Channels
        {
            int16_t ch0;     // 通道0（右摇杆水平）
            int16_t ch1;     // 通道1（右摇杆竖直）
            int16_t ch2;     // 通道2（左摇杆竖直，注意与 DT7 定义相反）
            int16_t ch3;     // 通道3（左摇杆水平，注意与 DT7 定义相反）
            int16_t scroll;  // 拨轮值（364~1684，中值 1024）
            uint8_t mode_sw; // 挡位切换开关（C=0, N=1, S=2）
        };

        // 图传接收端按键状态
        struct Buttons
        {
            uint8_t pause;   // 暂停按键（0:未按下, 1:按下）
            uint8_t fn_l;    // 自定义按键（左）（0:未按下, 1:按下）
            uint8_t fn_r;    // 自定义按键（右）（0:未按下, 1:按下）
            uint8_t trigger; // 扳机键（0:未按下, 1:按下）
        };

        // 坐标（以中值为中心，范围 -660~660）
        struct Coordinates
        {
            int16_t left_stick_x;  // 左摇杆X坐标（通道3去中值）
            int16_t left_stick_y;  // 左摇杆Y坐标（通道2去中值）
            int16_t right_stick_x; // 右摇杆X坐标（通道0去中值）
            int16_t right_stick_y; // 右摇杆Y坐标（通道1去中值）
            int16_t scroll;        // 拨轮坐标（去中值）
        };

        // 摇杆位置（每轴 -1.0~1.0）
        struct StickPosition
        {
            float left_x;
            float left_y;
            float right_x;
            float right_y;
            float scroll;
        };

        // 鼠标数据
        struct Mouse
        {
            int16_t x;      // X轴移动速度（负值表示向左）
            int16_t y;      // Y轴移动速度（负值表示向后）
            int16_t z;      // Z轴滚轮速度（负值表示向后滚）
            uint8_t left;   // 鼠标左键状态
            uint8_t right;  // 鼠标右键状态
            uint8_t middle; // 鼠标中键状态
        };

        // 挡位切换开关位置枚举
        enum ModeSwitch
        {
            MODE_C = 0, // C 挡
            MODE_N = 1, // N 挡
            MODE_S = 2  // S 挡
        };

        // 兼容虚拟 S1/S2 拨杆编码的开关位置枚举（用于复用底盘通信与状态机协议）
        enum SwitchPosition
        {
            UP = 1,     // 上
            MIDDLE = 3, // 中
            DOWN = 2    // 下
        };

        // 键盘按键位掩码（与 DT7 保持一致）
        enum Keyboard
        {
            KEY_W = (1 << 0),     // W键
            KEY_S = (1 << 1),     // S键
            KEY_A = (1 << 2),     // A键
            KEY_D = (1 << 3),     // D键
            KEY_SHIFT = (1 << 4), // Shift键
            KEY_CTRL = (1 << 5),  // Ctrl键
            KEY_Q = (1 << 6),     // Q键
            KEY_E = (1 << 7),     // E键
            KEY_R = (1 << 8),     // R键
            KEY_F = (1 << 9),     // F键
            KEY_G = (1 << 10),    // G键
            KEY_Z = (1 << 11),    // Z键
            KEY_X = (1 << 12),    // X键
            KEY_C = (1 << 13),    // C键
            KEY_V = (1 << 14),    // V键
            KEY_B = (1 << 15)     // B键
        };

        // CRC-16 校验算法模式（默认使用大疆裁判系统/图传官方示例代码一致的 MCRF4XX）
        enum class CrcMode : uint8_t
        {
            MCRF4XX = 0,     // 多项式 0x1021（输入输出反转 0x8408），初值 0xFFFF，无异或，小端存储
            CCITT_FALSE = 1  // 多项式 0x1021（无输入输出反转），初值 0xFFFF，无异或，小端存储
        };

        // 构造函数：初始化成员与断连监测阈值
        explicit ImageRemoter(int timeThreshold = 100)
            : channels_{},
              buttons_{},
              coordinates_{},
              mouse_{},
              pending_mouse_x_(0),
              pending_mouse_y_(0),
              keyboard_(0),
              stick_position_{},
              statewatch_(timeThreshold),
              deadzone_(0.0f),
              crc_mode_(CrcMode::MCRF4XX),
              rx_buffer_{},
              rx_size_(0),
              valid_frame_count_(0),
              crc_error_count_(0)
        {
        }

        ~ImageRemoter() = default;

        // ======================================================
        // 核心函数：数据解析入口
        // ======================================================

        /**
         * @brief 解析单帧 21 字节原始数据（含帧头与 CRC-16 校验）
         * @param data 指向长度至少为 21 字节的帧缓冲区
         * @return 校验通过并解析成功返回 true，否则返回 false（保留上次有效数据）
         */
        bool parseData(const uint8_t *data);

        /**
         * @brief 字节流解析入口（适用于 DMA+IDLE 分包、粘包及错位恢复）
         * @param data 指向本次收到的字节缓冲区
         * @param size 本次收到的字节长度
         * @return 本次调用中至少成功解析出一帧时返回 true
         */
        bool parseData(const uint8_t *data, uint16_t size);

        /**
         * @brief 重置内部拼帧缓冲区（串口错误恢复时调用，保留最后一次有效数据）
         */
        void resetReceiveBuffer();

        // ======================================================
        // 对外接口（对齐 DT7 命名并补充 VT03/VT13 专属按键接口）
        // ======================================================

        // 通道数据（364~1684，中值 1024）
        inline int16_t get_ch0() const { return channels_.ch0; }
        inline int16_t get_ch1() const { return channels_.ch1; }
        inline int16_t get_ch2() const { return channels_.ch2; }
        inline int16_t get_ch3() const { return channels_.ch3; }
        inline int16_t get_scroll() const { return channels_.scroll; }
        inline int16_t get_dial() const { return channels_.scroll; }

        // 摇杆与拨轮归一化数据（-1.0 ~ 1.0）
        inline float get_left_x() const { return stick_position_.left_x; }
        inline float get_left_y() const { return stick_position_.left_y; }
        inline float get_right_x() const { return stick_position_.right_x; }
        inline float get_right_y() const { return stick_position_.right_y; }
        inline float get_scroll_() const { return stick_position_.scroll; }
        inline float get_dial_() const { return stick_position_.scroll; }

        // 坐标数据（-660 ~ 660，已做死区补偿）
        inline int16_t get_left_stick_x() const { return coordinates_.left_stick_x; }
        inline int16_t get_left_stick_y() const { return coordinates_.left_stick_y; }
        inline int16_t get_right_stick_x() const { return coordinates_.right_stick_x; }
        inline int16_t get_right_stick_y() const { return coordinates_.right_stick_y; }
        inline int16_t get_scroll_660() const { return coordinates_.scroll; }
        inline int16_t get_dial_660() const { return coordinates_.scroll; }

        // 鼠标数据
        inline int16_t get_mouseX() const { return mouse_.x; }
        inline int16_t get_mouseY() const { return mouse_.y; }
        inline int16_t get_mouseZ() const { return mouse_.z; }
        inline bool get_mouseLeft() const { return mouse_.left != 0; }
        inline bool get_mouseRight() const { return mouse_.right != 0; }
        inline bool get_mouseMiddle() const { return mouse_.middle != 0; }

        // 取出自上次调用以来累计的有符号鼠标位移
        void ConsumeMouseDelta(int32_t &x, int32_t &y);

        // 图传遥控器开关与按键数据
        inline uint8_t get_mode_sw() const { return channels_.mode_sw; }
        inline bool get_pause() const { return buttons_.pause != 0; }
        inline bool get_fn_l() const { return buttons_.fn_l != 0; }
        inline bool get_fn_r() const { return buttons_.fn_r != 0; }
        inline bool get_trigger() const { return buttons_.trigger != 0; }

        // 键盘数据
        inline bool get_key(Keyboard key) const { return (keyboard_ & static_cast<uint16_t>(key)) != 0; }
        inline uint16_t get_keyboard() const { return keyboard_; }

        // 状态检测与配置
        void updateTimestamp()
        {
            statewatch_.UpdateLastTime();
        }

        bool isConnected()
        {
            statewatch_.UpdateTime();
            statewatch_.CheckStatus();
            if (statewatch_.GetStatus() == BSP::WATCH_STATE::Status::OFFLINE)
            {
                BSP::WATCH_STATE::BuzzerManagerSimple::getInstance().requestRemoteRing();
            }
            return statewatch_.GetStatus() == BSP::WATCH_STATE::Status::ONLINE;
        }

        float DeadzoneCompensation(float value) const
        {
            if (std::abs(value) < deadzone_)
            {
                value = 0.0f;
            }
            return value;
        }

        /**
         * @brief 设置死区，适用于 -660~660 与 -1.0~1.0
         * @param deadzone 死区大小（基于 -660~660 坐标范围）
         */
        void SetDeadzone(float deadzone) { deadzone_ = deadzone; }

        // CRC-16 校验模式配置
        void SetCrcMode(CrcMode mode) { crc_mode_ = mode; }
        inline CrcMode get_crc_mode() const { return crc_mode_; }

        // 调试统计接口
        inline uint32_t get_valid_frame_count() const { return valid_frame_count_; }
        inline uint32_t get_crc_error_count() const { return crc_error_count_; }

        // CRC-16 计算工具函数
        static uint16_t calcCrc16Mcrf4xx(const uint8_t *data, uint16_t length);
        static uint16_t calcCrc16CcittFalse(const uint8_t *data, uint16_t length);

    private:
        /**
         * @brief 按位提取数据（小端位序，支持跨字节）
         * @param data 数据数组指针
         * @param startBit 起始位偏移（从 0 开始）
         * @param length 要提取的位数（最多 16 位）
         * @return 提取的无符号位数据
         */
        uint16_t extractBits(const uint8_t *data, uint32_t startBit, uint8_t length) const;

        /**
         * @brief 合并两个字节为 int16 值（小端序）
         */
        int16_t extract16Bits(uint8_t low_byte, uint8_t high_byte) const;

        /**
         * @brief 合并两个字节为 uint16 值（小端序）
         */
        uint16_t extractU16Bits(uint8_t low_byte, uint8_t high_byte) const;

        /**
         * @brief 限制通道值在 [CHANNEL_VALUE_MIN, CHANNEL_VALUE_MAX] 范围内
         */
        int16_t mapChannelValue(uint16_t value) const;

        /**
         * @brief 校验完整帧的 CRC-16（末尾 2 字节小端存储）
         */
        bool verifyCrc16(const uint8_t *frame, uint16_t length) const;

        Channels channels_;
        Buttons buttons_;
        Coordinates coordinates_;
        Mouse mouse_;
        volatile int32_t pending_mouse_x_;
        volatile int32_t pending_mouse_y_;
        uint16_t keyboard_;
        StickPosition stick_position_;
        BSP::WATCH_STATE::StateWatch statewatch_;
        float deadzone_;
        CrcMode crc_mode_;
        uint8_t rx_buffer_[PROTOCOL_LENGTH];
        uint8_t rx_size_;
        uint32_t valid_frame_count_;
        uint32_t crc_error_count_;
    };

    using VT03 = ImageRemoter;

} // namespace BSP::IMAGE_REMOTER

#endif // VT03_HPP
