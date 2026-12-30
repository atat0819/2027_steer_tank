#include "friction_fsm.hpp"
#include "../user/core/BSP/RemoteControl/DT7.hpp"

using Remote = BSP::REMOTE_CONTROL::RemoteController;

float left_friction_direction = 1.0f;   // 左轮 ID2，+1 正转，-1 反转
float right_friction_direction = 1.0f;  // 右轮 ID3，+1 正转，-1 反转
float bottom_friction_direction = -1.0f; // 下轮 ID4，+1 正转，-1 反转

void Class_Friction_FSM::Init()
{
    Class_FSM::Init(FRICTION_STATUS_COUNT, FRICTION_STOP);
    left_control_output = 0.0f;
    right_control_output = 0.0f;
    bottom_control_output = 0.0f;
    current_mode = FRICTION_MODE_STOP;
    state_enter_ms = 0U;
}

void Class_Friction_FSM::Enter_Status(uint8_t next_status, uint32_t now_ms)
{
    Set_Status(next_status);
    state_enter_ms = now_ms;
}

bool Class_Friction_FSM::Is_Speed_Ready(float left_speed,
                                        float right_speed,
                                        float bottom_speed) const
{
    return left_speed * left_friction_direction >= READY_SPEED_THRESHOLD &&
           right_speed * right_friction_direction >= READY_SPEED_THRESHOLD &&
           bottom_speed * bottom_friction_direction >= READY_SPEED_THRESHOLD;
}

static uint8_t DetermineFrictionMode(const struct Struct_Friction_Input &input)
{
    if (input.is_keymouse)
    {
        return input.friction_on ? FRICTION_MODE_ON : FRICTION_MODE_STOP;
    }

    if (input.s1 < 1 || input.s1 > 3 || input.s2 < 1 || input.s2 > 3)
        return FRICTION_MODE_STOP;

    if (input.s1 == Remote::DOWN && input.s2 == Remote::DOWN)
    {
        return FRICTION_MODE_STOP;
    }
    else if (input.s1 == Remote::DOWN && input.s2 == Remote::MIDDLE)
    {
        return FRICTION_MODE_STOP;
    }
    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::DOWN)
    {
        return FRICTION_MODE_STOP;
    }
    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::MIDDLE)
    {
        return FRICTION_MODE_STOP;
    }

    else if (input.s1 == Remote::MIDDLE && input.s2 == Remote::UP)
    {
        return FRICTION_MODE_STOP;
    }
    else
    {
        return FRICTION_MODE_ON;
    }

    return FRICTION_MODE_ON;
}

void Class_Friction_FSM::Update(const Struct_Friction_Input &input,
                                float left_speed,
                                float right_speed,
                                float bottom_speed,
                                uint32_t now_ms)
{
    current_mode = DetermineFrictionMode(input);

    if (current_mode == FRICTION_MODE_STOP)
    {
        left_control_output = 0.0f;
        right_control_output = 0.0f;
        bottom_control_output = 0.0f;
        Enter_Status(FRICTION_STOP, now_ms);
    }
    else
    {
        switch (Get_Now_Status_Serial())
    {
    case FRICTION_STOP:
        left_control_output = 0.0f;
        right_control_output = 0.0f;
        bottom_control_output = 0.0f;

        if (current_mode == FRICTION_MODE_ON)
        {
            Enter_Status(FRICTION_STARTING, now_ms);
        }
        break;

    case FRICTION_STARTING:
        left_control_output = left_friction_direction * TARGET_SPEED;
        right_control_output = right_friction_direction * TARGET_SPEED;
        bottom_control_output = bottom_friction_direction * TARGET_SPEED;

        if (current_mode == FRICTION_MODE_STOP)
        {
            Enter_Status(FRICTION_STOP, now_ms);
        }
        else if (Is_Speed_Ready(left_speed, right_speed, bottom_speed) &&
                 static_cast<uint32_t>(now_ms - state_enter_ms) >= STARTING_TIME_MS)
        {
            Enter_Status(FRICTION_READY, now_ms);
        }
        break;

    case FRICTION_READY:
        left_control_output = left_friction_direction * TARGET_SPEED;
        right_control_output = right_friction_direction * TARGET_SPEED;
        bottom_control_output = bottom_friction_direction * TARGET_SPEED;

        if (current_mode == FRICTION_MODE_STOP)
        {
            Enter_Status(FRICTION_STOP, now_ms);
        }
        else if (!Is_Speed_Ready(left_speed, right_speed, bottom_speed))
        {
            Enter_Status(FRICTION_STARTING, now_ms);
        }
        break;

    default:
        left_control_output = 0.0f;
        right_control_output = 0.0f;
        bottom_control_output = 0.0f;
        Enter_Status(FRICTION_STOP, now_ms);
        break;
    }
    }
}

float Class_Friction_FSM::Get_Left_Control_Output()
{
    return left_control_output;
}

float Class_Friction_FSM::Get_Right_Control_Output()
{
    return right_control_output;
}

float Class_Friction_FSM::Get_Bottom_Control_Output()
{
    return bottom_control_output;
}

uint8_t Class_Friction_FSM::Is_Ready()
{
    return Get_Now_Status_Serial() == FRICTION_READY;
}
