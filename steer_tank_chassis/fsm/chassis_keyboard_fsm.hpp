#ifndef CHASSIS_KEYBOARD_FSM_HPP
#define CHASSIS_KEYBOARD_FSM_HPP

#include <stdint.h>

struct KeyboardMotionCommand
{
    float vx;
    float vy;
    bool shift_pressed;
    bool follow_enabled; // 兼容保留，Z 停用后恒为 false
    bool valid;
    bool gantry_fast;
    bool gantry_forward;
    bool gantry_reverse;
    bool gantry_2006_cv_forward;
    bool gantry_2006_cv_reverse;
    bool gantry_2006_fg_forward;
    bool gantry_2006_fg_reverse;
};

class ChassisKeyboardFSM
{
public:
    enum KeyMask : uint16_t
    {
        KEY_W     = (1U << 0),
        KEY_S     = (1U << 1),
        KEY_A     = (1U << 2),
        KEY_D     = (1U << 3),
        KEY_SHIFT = (1U << 4),
        KEY_CTRL  = (1U << 5),
        KEY_F     = (1U << 9),
        KEY_G     = (1U << 10),
        KEY_Z     = (1U << 11),
        KEY_X     = (1U << 12),
        KEY_C     = (1U << 13),
        KEY_V     = (1U << 14),
    };

    static constexpr uint32_t KEY_DEBOUNCE_MS = 20U; // 首次键盘采样及后续单键变化需要保持稳定的时间（ms）。

    void Init();
    void Update(uint16_t raw_key_mask,
                bool keyboard_mode,
                bool keyboard_online,
                uint32_t now_tick);

    const KeyboardMotionCommand& GetCommand() const { return command_; }

private:
    void Reset();
    void UpdateCommand();

    uint16_t stable_key_mask_ = 0;
    uint16_t last_raw_key_mask_ = 0;
    uint32_t key_change_tick_[16] = {};

    uint32_t first_sample_tick_ = 0;
    bool first_sample_pending_ = true;
    bool stable_mask_initialized_ = false;


    KeyboardMotionCommand command_{};
};

#endif // CHASSIS_KEYBOARD_FSM_HPP
