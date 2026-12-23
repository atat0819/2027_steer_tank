#include "transfer_image_fsm.hpp"

void Class_Transfer_Image_FSM::Init()
{
    Class_FSM::Init(TRANSFER_IMAGE_STATUS_COUNT, TRANSFER_IMAGE_DISABLED);
    target_requested_ = false;
    was_keymouse_ = false;
    b_was_pressed_ = false;
    command_sent_ = false;
    last_command_tick_ = 0;
}

void Class_Transfer_Image_FSM::Update(bool enabled, bool is_keymouse, bool b_pressed,
                                      uint32_t now, bool gyro_active)
{
    const bool was_enabled = Is_Enabled();
    const bool previous_target_requested = target_requested_;
    if (!enabled)
    {
        if (Get_State() != TRANSFER_IMAGE_DISABLED)
        {
            Set_Status(TRANSFER_IMAGE_DISABLED);
            command_sent_ = false;
        }
        target_requested_ = false;
        was_keymouse_ = false;
        b_was_pressed_ = b_pressed;
        return;
    }

    // 自旋期间仍记录B电平，退出后必须松开再按，不补执行被忽略的按键。
    const bool b_edge = is_keymouse && was_keymouse_ &&
                        b_pressed && !b_was_pressed_;
    if (!is_keymouse || Get_State() == TRANSFER_IMAGE_DISABLED)
    {
        target_requested_ = false;
    }
    else if (b_edge && !gyro_active)
    {
        target_requested_ = !target_requested_;
    }
    was_keymouse_ = is_keymouse;
    b_was_pressed_ = b_pressed;

    if (!was_enabled || target_requested_ != previous_target_requested)
    {
        command_sent_ = false;
    }

    const bool at_target = command_sent_ && now - last_command_tick_ >= MOVE_TIME_MS;
    const uint8_t next_state = target_requested_
        ? (at_target ? TRANSFER_IMAGE_TARGET_HOLD : TRANSFER_IMAGE_MOVING_TO_TARGET)
        : (at_target ? TRANSFER_IMAGE_HOME_HOLD : TRANSFER_IMAGE_RETURNING_HOME);
    if (Get_State() != next_state)
    {
        Set_Status(next_state);
    }
}

bool Class_Transfer_Image_FSM::Need_Send_Command() const
{
    return !command_sent_;
}

void Class_Transfer_Image_FSM::Mark_Command_Sent(uint32_t now)
{
    command_sent_ = true;
    last_command_tick_ = now;
}
