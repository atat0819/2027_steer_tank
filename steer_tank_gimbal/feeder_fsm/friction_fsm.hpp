#ifndef FRICTION_FSM_HPP
#define FRICTION_FSM_HPP

#include "../user/core/Alg/FSM/alg_fsm.hpp"
#include <math.h>

// 各轮方向系数只设为 +1 或 -1，可在 Keil Watch 中调整。
extern float left_friction_direction;   // CAN2 ID2
extern float right_friction_direction;  // CAN2 ID1
extern float bottom_friction_direction; // CAN2 ID3

enum Enum_Friction_Mode
{
    FRICTION_MODE_STOP = 0,
    FRICTION_MODE_ON,
};

enum Enum_Friction_Status
{
    FRICTION_STOP = 0,
    FRICTION_STARTING,
    FRICTION_READY,
    FRICTION_STATUS_COUNT
};

typedef struct Struct_Friction_Input
{
    uint8_t  s1, s2;
    bool     friction_on;
    bool     is_keymouse;
};

class Class_Friction_FSM : public Class_FSM
{
public:
    void Init();

    void Update(const Struct_Friction_Input &input,
                float left_speed,
                float right_speed,
                float bottom_speed,
                uint32_t now_ms);

    float Get_Left_Control_Output();
    float Get_Right_Control_Output();
    float Get_Bottom_Control_Output();

    uint8_t Is_Ready();

private:
    void Enter_Status(uint8_t next_status, uint32_t now_ms);
    bool Is_Speed_Ready(float left_speed,
                        float right_speed,
                        float bottom_speed) const;

private:
    float left_control_output = 0.0f;
    float right_control_output = 0.0f;
    float bottom_control_output = 0.0f;

    uint8_t current_mode = FRICTION_MODE_STOP;
    uint32_t state_enter_ms = 0U;

    static constexpr float TARGET_SPEED = 4600.0f; // 转速幅值，rpm
    static constexpr float READY_SPEED_THRESHOLD = 4600.0f;
    static constexpr uint32_t STARTING_TIME_MS = 1000U;
};
#endif
