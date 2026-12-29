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
    fwd_armed                    = 1;
    rev_armed                    = 1;
    single_shot_pending          = 0;
    manual_reverse_pending       = 0;
    control_type                 = FEEDER_CONTROL_STOP;
    angle_initialized            = 0;
    single_shot_target_locked    = 0;
    manual_reverse_target_locked = 0;
    state_enter_ms               = 0U;
    stall_start_ms               = 0U;
    stall_timer_active           = 0U;
}

void Class_Feeder_FSM::Enter_Status(uint8_t next_status, uint32_t now_ms)
{
    Set_Status(next_status);
    state_enter_ms = now_ms;
    stall_timer_active = 0U;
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

bool Class_Feeder_FSM::Is_Single_Shot_Finished(float current_speed, uint32_t now_ms)
{
    const float single_shot_error = fabs(single_shot_target_angle - accumulated_angle);

    if (single_shot_error <= SINGLE_SHOT_FINISH_THRESHOLD &&
        fabs(current_speed) <= SINGLE_SHOT_FINISH_SPEED_RPM)
    {
        stall_timer_active = 0U;
        return true;
    }

    if (single_shot_error > SINGLE_SHOT_FINISH_THRESHOLD &&
        fabs(current_speed) <= SINGLE_SHOT_STALL_SPEED_RPM)
    {
        if (stall_timer_active == 0U)
        {
            stall_timer_active = 1U;
            stall_start_ms = now_ms;
        }
        else if (static_cast<uint32_t>(now_ms - stall_start_ms) >= SINGLE_SHOT_STALL_MS)
        {
            stall_timer_active = 0U;
            return true;
        }
    }
    else
    {
        stall_timer_active = 0U;
    }

    return false;
}

bool Class_Feeder_FSM::Is_Manual_Reverse_Finished(float current_speed) const
{
    return fabs(manual_reverse_target_angle - accumulated_angle) <= SINGLE_SHOT_FINISH_THRESHOLD &&
           fabs(current_speed) <= SINGLE_SHOT_FINISH_SPEED_RPM;
}

void Class_Feeder_FSM::Update_Single_Shot_Phase_Correction()
{
    const float signed_error = accumulated_angle - single_shot_target_angle;
    if (fabs(signed_error) <= SINGLE_SHOT_PHASE_CORRECTION_LIMIT)
    {
        single_shot_phase_correction = signed_error;
    }
    else
    {
        single_shot_phase_correction = 0.0f;
    }
}

void Class_Feeder_FSM::DetermineFeederModeAndTrigger(const Struct_Feeder_Input &input,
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

        if (input.vision_mode)
        {
            trigger_pressed = input.vision_fire ? FEEDER_TRIGGER_FORWARD : FEEDER_TRIGGER_NONE;
        }
        else
        {
            trigger_pressed = input.fire_triggered ? FEEDER_TRIGGER_FORWARD : FEEDER_TRIGGER_NONE;
        }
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

    trigger_pressed = FEEDER_TRIGGER_NONE;

    if (feeder_mode == FEEDER_MODE_CONTINUOUS)
    {
        trigger_pressed = (input.scroll_value > 0.95f) ? FEEDER_TRIGGER_FORWARD : FEEDER_TRIGGER_NONE;
    }
    else if (feeder_mode == FEEDER_MODE_SINGLE)
    {
        if (fwd_armed && input.scroll_value > 0.95f)
        {
            if (!input.vision_mode)
            {
                trigger_pressed = FEEDER_TRIGGER_FORWARD;
            }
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

        if (input.vision_mode &&
            trigger_pressed == FEEDER_TRIGGER_NONE &&
            input.vision_fire)
        {
            trigger_pressed = FEEDER_TRIGGER_FORWARD;
        }
    }
}

void Class_Feeder_FSM::Update(const Struct_Feeder_Input &input,
                              float   feeder_current_angle,
                              float   current_speed,
                              float   current_iq,
                              uint32_t now_ms)
{
    Update_Accumulated_Angle(feeder_current_angle);
    const uint32_t state_elapsed_ms = static_cast<uint32_t>(now_ms - state_enter_ms);

    uint8_t feeder_mode = FEEDER_MODE_STOP;
    uint8_t trigger_pressed = FEEDER_TRIGGER_NONE;
    DetermineFeederModeAndTrigger(input, feeder_mode, trigger_pressed);

    current_mode            = feeder_mode;
    current_trigger_pressed = trigger_pressed;

    const uint8_t forward_rising_edge =
        (trigger_pressed == FEEDER_TRIGGER_FORWARD) &&
        (last_trigger_pressed != FEEDER_TRIGGER_FORWARD);
    const uint8_t reverse_rising_edge =
        (trigger_pressed == FEEDER_TRIGGER_REVERSE) &&
        (last_trigger_pressed != FEEDER_TRIGGER_REVERSE);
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
        single_shot_pending          = 0;
        manual_reverse_pending       = 0;
        single_shot_target_locked    = 0;
        manual_reverse_target_locked = 0;
        single_shot_phase_correction = 0.0f;
        Enter_Status(FEEDER_STOP, now_ms);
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
            Enter_Status(FEEDER_CONTINUOUS_SHOT, now_ms);
        }
        else if (current_mode != FEEDER_MODE_STOP && manual_reverse_pending != 0U)
        {
            manual_reverse_pending = 0;
            single_shot_phase_correction = 0.0f;
            manual_reverse_target_angle = accumulated_angle + MANUAL_REVERSE_ANGLE;
            manual_reverse_target_locked = 1;
            Enter_Status(FEEDER_MANUAL_REVERSE, now_ms);
        }
        else if (single_shot_pending != 0U && input.single_shot_allowed)
        {
            single_shot_pending = 0;
            single_shot_target_angle = Calculate_Single_Shot_Target();
            single_shot_target_locked = 1;
            Enter_Status(FEEDER_SINGLE_SHOT, now_ms);
        }
        else if (current_mode == FEEDER_MODE_SINGLE &&
                 current_trigger_pressed == FEEDER_TRIGGER_FORWARD &&
                 input.single_shot_allowed)
        {
            single_shot_target_angle = Calculate_Single_Shot_Target();
            single_shot_target_locked = 1;
            Enter_Status(FEEDER_SINGLE_SHOT, now_ms);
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

        if (Is_Single_Shot_Finished(current_speed, now_ms) ||
            state_elapsed_ms >= SINGLE_SHOT_TIMEOUT_MS)
        {
            Enter_Status(FEEDER_SINGLE_COOLDOWN, now_ms);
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
            Enter_Status(FEEDER_STOP, now_ms);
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
            state_elapsed_ms >= MANUAL_REVERSE_TIMEOUT_MS)
        {
            Enter_Status(FEEDER_STOP, now_ms);
        }
        break;

    case FEEDER_SINGLE_COOLDOWN:
        control_type  = FEEDER_CONTROL_ANGLE;
        control_output = single_shot_target_angle;

        {
            const float cooldown_error = fabs(single_shot_target_angle - accumulated_angle);
            const float cooldown_speed = fabs(current_speed);
            const uint8_t remote_hold_min_done =
                (state_elapsed_ms >= SINGLE_SHOT_REMOTE_HOLD_MS);
            const uint8_t remote_hold_settled =
                (cooldown_error <= SINGLE_SHOT_SETTLE_THRESHOLD &&
                 cooldown_speed <= SINGLE_SHOT_SETTLE_SPEED_RPM);
            const uint8_t remote_hold_timeout =
                (state_elapsed_ms >= SINGLE_SHOT_REMOTE_HOLD_TIMEOUT_MS);

            const bool allow_settle_exit =
                (current_trigger_pressed == FEEDER_TRIGGER_NONE) || input.vision_mode;

            if (state_elapsed_ms >= SINGLE_SHOT_COOLDOWN_MS ||
                (allow_settle_exit &&
                 remote_hold_min_done &&
                 (remote_hold_settled || remote_hold_timeout)))
            {
                Update_Single_Shot_Phase_Correction();
                Enter_Status(FEEDER_STOP, now_ms);
            }
        }
        break;

    default:
        control_type  = FEEDER_CONTROL_STOP;
        control_output = 0.0f;
        single_shot_target_locked    = 0;
        manual_reverse_target_locked = 0;
        single_shot_phase_correction = 0.0f;
        Enter_Status(FEEDER_STOP, now_ms);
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
