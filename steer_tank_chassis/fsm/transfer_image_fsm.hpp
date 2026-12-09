#ifndef TRANSFER_IMAGE_FSM_HPP
#define TRANSFER_IMAGE_FSM_HPP

#include "../user/core/Alg/FSM/alg_fsm.hpp"

enum Enum_Transfer_Image_Status
{
    TRANSFER_IMAGE_DISABLED = 0,
    TRANSFER_IMAGE_HOME_HOLD,
    TRANSFER_IMAGE_MOVING_TO_TARGET,
    TRANSFER_IMAGE_TARGET_HOLD,
    TRANSFER_IMAGE_RETURNING_HOME,
    TRANSFER_IMAGE_STATUS_COUNT
};

class Class_Transfer_Image_FSM : public Class_FSM
{
public:
    static constexpr float HOME_ANGLE_DEG = 0.0f;
    static constexpr float TARGET_ANGLE_DEG = 90.0f;
    static constexpr float POSITION_TOLERANCE_DEG = 2.0f;
    static constexpr uint16_t MOVE_TIME_MS = 1000;

    void Init();
    // enabled由任务层的有效输入、双下和现有看门狗解锁状态决定。
    // 任务传入角度反馈；状态机只做判断，不调用舵机驱动。
    void Update(bool enabled, bool is_keymouse, bool b_pressed,
                bool feedback_valid, float current_angle_deg, bool gyro_active = false);
    bool Is_Enabled() const { return Now_Status_Serial != TRANSFER_IMAGE_DISABLED; }
    float Get_Target_Angle() const { return target_requested_ ? TARGET_ANGLE_DEG : HOME_ANGLE_DEG; }
    uint8_t Get_State() const { return Now_Status_Serial; }

    // 最近一次Update的有效反馈是否到达90°目标位或0°初始位，容差±2°。
    bool is_upto_target_position() const;
    bool is_upto_home_position() const;
    // 判断是否有待发指令；任务在驱动发送成功后调用Mark_Command_Sent。
    bool Need_Send_Command(uint32_t now) const;
    void Mark_Command_Sent(uint32_t now);

private:
    bool target_requested_ = false;
    bool was_keymouse_ = false;
    bool b_was_pressed_ = false;
    bool feedback_valid_ = false;
    float current_angle_deg_ = 0.0f;
    bool command_sent_ = false;
    uint32_t last_command_tick_ = 0;
};

#endif // TRANSFER_IMAGE_FSM_HPP
