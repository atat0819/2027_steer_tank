#include "feeder_fsm.hpp"
#include "../user/core/BSP/RemoteControl/DT7.hpp"

using Remote = BSP::REMOTE_CONTROL::RemoteController;

void Class_Feeder_FSM::Init()
{
    Class_FSM::Init(FEEDER_STATUS_COUNT, FEEDER_STOP);
    control_output               = 0.0f;
    raw_angle                    = 0.0f;
    accumulated_angle            = 0.0f;
    single_shot_target_angle     = 0.0f;
    manual_reverse_target_angle  = 0.0f;
    single_shot_phase_correction = 0.0f;
    last_trigger_pressed         = 0;
    current_mode                 = FEEDER_MODE_STOP;
    current_trigger_pressed      = 0;
    single_shot_pending          = 0;
    manual_reverse_pending       = 0;
    control_type                 = FEEDER_CONTROL_STOP;
    angle_initialized            = 0;
    single_shot_target_locked    = 0;
    manual_reverse_target_locked = 0;
    single_shot_stall_ticks      = 0;
}

void Class_Feeder_FSM::Update_Accumulated_Angle(float feeder_current_angle)
{
    raw_angle         = feeder_current_angle;
    accumulated_angle = feeder_current_angle;
    angle_initialized = 1;
}

float Class_Feeder_FSM::Calculate_Single_Shot_Target() const
{
    return accumulated_angle + SINGLE_SHOT_ANGLE - single_shot_phase_correction;
}

bool Class_Feeder_FSM::Is_Single_Shot_Finished(float current_speed)
{
    const float single_shot_error = fabs(single_shot_target_angle - accumulated_angle);

    if (single_shot_error <= SINGLE_SHOT_FINISH_THRESHOLD &&
        fabs(current_speed) <= SINGLE_SHOT_FINISH_SPEED_RPM)
    {
        single_shot_stall_ticks = 0;
        return true;
    }

    if (single_shot_error > SINGLE_SHOT_FINISH_THRESHOLD &&
        fabs(current_speed) <= SINGLE_SHOT_STALL_SPEED_RPM)
    {
        if (++single_shot_stall_ticks >= SINGLE_SHOT_STALL_TICKS)
        {
            single_shot_stall_ticks = 0;
            return true;
        }
    }
    else
    {
        single_shot_stall_ticks = 0;
    }

    return false;
}

bool Class_Feeder_FSM::Is_Manual_Reverse_Finished(float current_speed) const
{
    return fabs(manual_reverse_target_angle - accumulated_angle) <= SINGLE_SHOT_FINISH_THRESHOLD &&
           fabs(current_speed) <= SINGLE_SHOT_FINISH_SPEED_RPM;
}

static void DetermineFeederModeAndTrigger(const Struct_Feeder_Input &input,
                                          uint8_t &feeder_mode,
                                          uint8_t &trigger_pressed)
{
    if (input.s1 < 1 || input.s1 > 3 || input.s2 < 1 || input.s2 > 3)
    {
        feeder_mode     = FEEDER_MODE_STOP;
        trigger_pressed = FEEDER_TRIGGER_NONE;
        return;
    }

    if (input.is_keymouse)
    {
        if (input.friction_on)
        {
            feeder_mode = FEEDER_MODE_SINGLE;
        }
        else
        {
            feeder_mode = FEEDER_MODE_STOP;
        }

        trigger_pressed = input.fire_triggered ? FEEDER_TRIGGER_FORWARD : FEEDER_TRIGGER_NONE;
        return;
    }

    if (input.s1 == Remote::DOWN && input.s2 == Remote::DOWN)
    {
        feeder_mode = FEEDER_MODE_STOP;
    }
    else if (input.s1 == Remote::DOWN && input.s2 == Remote::MIDDLE)
    {
        feeder_mode = FEEDER_MODE_STOP;
    }
    else if (input.s1 == Remote::DOWN && input.s2 == Remote::UP)
    {
        feeder_mode = FEEDER_MODE_SINGLE;
    }
    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::DOWN)
    {
        feeder_mode = FEEDER_MODE_STOP;
    }
    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::MIDDLE)
    {
        feeder_mode = FEEDER_MODE_STOP;
    }
    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::UP)
    {
        feeder_mode = FEEDER_MODE_STOP;
    }
    else if (input.s1 == Remote::UP && input.s2 == Remote::DOWN)
    {
        feeder_mode = FEEDER_MODE_SINGLE;
    }
    else if (input.s1 == Remote::UP && input.s2 == Remote::MIDDLE)
    {
        feeder_mode = FEEDER_MODE_SINGLE;
    }
    else if (input.s1 == Remote::UP && input.s2 == Remote::UP)
    {
        feeder_mode = FEEDER_MODE_SINGLE;
    }
    else
    {
        feeder_mode = FEEDER_MODE_STOP;
    }

    static uint8_t fwd_armed = 1;
    static uint8_t rev_armed = 1;
    trigger_pressed = FEEDER_TRIGGER_NONE;

    if (feeder_mode == FEEDER_MODE_CONTINUOUS)
    {
        trigger_pressed = (input.scroll_value > 0.95f) ? FEEDER_TRIGGER_FORWARD : FEEDER_TRIGGER_NONE;
    }
    else if (feeder_mode == FEEDER_MODE_SINGLE)
    {
        if (fwd_armed && input.scroll_value > 0.95f)
        {
            trigger_pressed = FEEDER_TRIGGER_FORWARD;
            fwd_armed = 0;
        }
        if (fabs(input.scroll_value) < 0.20f)
        {
            fwd_armed = 1;
        }

        if (rev_armed && input.scroll_value < -0.95f)
        {
            trigger_pressed = FEEDER_TRIGGER_REVERSE;
            rev_armed = 0;
        }
        if (input.scroll_value > -0.80f)
        {
            rev_armed = 1;
        }
    }
}

void Class_Feeder_FSM::Update(const Struct_Feeder_Input &input,
                              float   feeder_current_angle,
                              float   current_speed,
                              float   current_iq)
{
    Update_Accumulated_Angle(feeder_current_angle);

    uint8_t feeder_mode = FEEDER_MODE_STOP;
    uint8_t trigger_pressed = FEEDER_TRIGGER_NONE;
    DetermineFeederModeAndTrigger(input, feeder_mode, trigger_pressed);

    current_mode            = feeder_mode;
    current_trigger_pressed = trigger_pressed;

    const uint8_t forward_rising_edge =
        (trigger_pressed == FEEDER_TRIGGER_FORWARD) &&
        (last_trigger_pressed == FEEDER_TRIGGER_NONE);
    const uint8_t reverse_rising_edge =
        (trigger_pressed == FEEDER_TRIGGER_REVERSE) &&
        (last_trigger_pressed == FEEDER_TRIGGER_NONE);
    last_trigger_pressed = trigger_pressed;

    if (current_mode == FEEDER_MODE_SINGLE &&
        Get_Now_Status_Serial() == FEEDER_STOP &&
        forward_rising_edge != 0U &&
        input.single_shot_allowed)
    {
        single_shot_pending = 1;
    }

    if (current_mode != FEEDER_MODE_STOP && reverse_rising_edge != 0U)
    {
        manual_reverse_pending = 1;
    }

    if (current_mode == FEEDER_MODE_STOP)
    {
        control_type  = FEEDER_CONTROL_STOP;
        control_output = 0.0f;
        single_shot_target_locked    = 0;
        manual_reverse_target_locked = 0;
        single_shot_phase_correction = 0.0f;
        Set_Status(FEEDER_STOP);
    }
    else
    {
        switch (Get_Now_Status_Serial())
    {
    case FEEDER_STOP:
        control_type  = FEEDER_CONTROL_STOP;
        control_output = 0.0f;
        single_shot_target_locked    = 0;
        manual_reverse_target_locked = 0;

        if (current_mode == FEEDER_MODE_CONTINUOUS &&
            current_trigger_pressed == FEEDER_TRIGGER_FORWARD)
        {
            single_shot_phase_correction = 0.0f;
            Set_Status(FEEDER_CONTINUOUS_SHOT);
        }
        else if (current_mode != FEEDER_MODE_STOP && manual_reverse_pending != 0U)
        {
            manual_reverse_pending = 0;
            single_shot_phase_correction = 0.0f;
            manual_reverse_target_angle = accumulated_angle + MANUAL_REVERSE_ANGLE;
            manual_reverse_target_locked = 1;
            Set_Status(FEEDER_MANUAL_REVERSE);
        }
        else if (single_shot_pending != 0U && input.single_shot_allowed)
        {
            single_shot_pending = 0;
            single_shot_target_angle = Calculate_Single_Shot_Target();
            single_shot_target_locked = 1;
            Set_Status(FEEDER_SINGLE_SHOT);
        }
        else if (current_mode == FEEDER_MODE_SINGLE &&
                 current_trigger_pressed == FEEDER_TRIGGER_FORWARD &&
                 input.single_shot_allowed)
        {
            single_shot_target_angle = Calculate_Single_Shot_Target();
            single_shot_target_locked = 1;
            Set_Status(FEEDER_SINGLE_SHOT);
        }
        break;

    case FEEDER_SINGLE_SHOT:
        if (single_shot_target_locked == 0U)
        {
            single_shot_target_angle = Calculate_Single_Shot_Target();
            single_shot_target_locked = 1;
        }
        control_type  = FEEDER_CONTROL_ANGLE;
        control_output = single_shot_target_angle;

        if (Is_Single_Shot_Finished(current_speed) ||
            Status[FEEDER_SINGLE_SHOT].Count_Time >= SINGLE_SHOT_TIMEOUT_COUNT)
        {
            Set_Status(FEEDER_SINGLE_COOLDOWN);
        }
        break;

    case FEEDER_CONTINUOUS_SHOT:
        control_type  = FEEDER_CONTROL_SPEED;
        control_output = FORWARD_SPEED;
        single_shot_target_locked = 0;
        single_shot_phase_correction = 0.0f;

        if (current_mode != FEEDER_MODE_CONTINUOUS ||
            current_trigger_pressed != FEEDER_TRIGGER_FORWARD)
        {
            Set_Status(FEEDER_STOP);
        }
        break;

    case FEEDER_MANUAL_REVERSE:
        if (manual_reverse_target_locked == 0U)
        {
            manual_reverse_target_angle = accumulated_angle + MANUAL_REVERSE_ANGLE;
            manual_reverse_target_locked = 1;
        }
        control_type  = FEEDER_CONTROL_ANGLE;
        control_output = manual_reverse_target_angle;

        if (Is_Manual_Reverse_Finished(current_speed) ||
            Status[FEEDER_MANUAL_REVERSE].Count_Time >= MANUAL_REVERSE_TIMEOUT_COUNT)
        {
            Set_Status(FEEDER_STOP);
        }
        break;

    case FEEDER_SINGLE_COOLDOWN:
        control_type  = FEEDER_CONTROL_ANGLE;
        control_output = single_shot_target_angle;

        {
            const float cooldown_signed_error = accumulated_angle - single_shot_target_angle;
            const float cooldown_error = fabs(single_shot_target_angle - accumulated_angle);
            const float cooldown_speed = fabs(current_speed);
            const uint8_t remote_hold_min_done =
                (Status[FEEDER_SINGLE_COOLDOWN].Count_Time >= SINGLE_SHOT_REMOTE_HOLD_TICKS);
            const uint8_t remote_hold_settled =
                (cooldown_error <= SINGLE_SHOT_SETTLE_THRESHOLD &&
                 cooldown_speed <= SINGLE_SHOT_SETTLE_SPEED_RPM);
            const uint8_t remote_hold_timeout =
                (Status[FEEDER_SINGLE_COOLDOWN].Count_Time >= SINGLE_SHOT_REMOTE_HOLD_TIMEOUT_TICKS);

            if (Status[FEEDER_SINGLE_COOLDOWN].Count_Time >= SINGLE_SHOT_COOLDOWN_TICKS ||
                (current_trigger_pressed == FEEDER_TRIGGER_NONE &&
                 remote_hold_min_done &&
                 (remote_hold_settled || remote_hold_timeout)))
            {
                if (fabs(cooldown_signed_error) <= SINGLE_SHOT_PHASE_CORRECTION_LIMIT)
                {
                    single_shot_phase_correction = cooldown_signed_error;
                }
                else
                {
                    single_shot_phase_correction = 0.0f;
                }
                Set_Status(FEEDER_STOP);
            }
        }
        break;

    default:
        control_type  = FEEDER_CONTROL_STOP;
        control_output = 0.0f;
        single_shot_target_locked    = 0;
        manual_reverse_target_locked = 0;
        single_shot_phase_correction = 0.0f;
        Set_Status(FEEDER_STOP);
        break;
    }
    }
}

float Class_Feeder_FSM::Get_Control_Output()
{
    return control_output;
}

uint8_t Class_Feeder_FSM::Get_Control_Type()
{
    return control_type;
}

float Class_Feeder_FSM::Get_Accumulated_Angle()
{
    return accumulated_angle;
}

float Class_Feeder_FSM::Get_Single_Shot_Target_Angle()
{
    return single_shot_target_angle;
}

float Class_Feeder_FSM::Get_Manual_Reverse_Target_Angle()
{
    return manual_reverse_target_angle;
}
