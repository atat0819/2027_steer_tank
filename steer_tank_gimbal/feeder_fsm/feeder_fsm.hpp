#ifndef FEEDER_FSM_HPP
#define FEEDER_FSM_HPP

#include "../user/core/Alg/FSM/alg_fsm.hpp"
#include <math.h>

#define M_PI 3.14159265358979323846

enum Enum_Feeder_Mode
{
    FEEDER_MODE_STOP = 0,
    FEEDER_MODE_SINGLE,
    FEEDER_MODE_CONTINUOUS,
};

enum Enum_Feeder_Trigger
{
    FEEDER_TRIGGER_NONE = 0,
    FEEDER_TRIGGER_FORWARD,
    FEEDER_TRIGGER_REVERSE,
};

enum Enum_Feeder_Status
{
    FEEDER_STOP = 0,
    FEEDER_SINGLE_SHOT,
    FEEDER_CONTINUOUS_SHOT,
    FEEDER_MANUAL_REVERSE,
    FEEDER_SINGLE_COOLDOWN,
    FEEDER_STATUS_COUNT
};

enum Enum_Feeder_Control_Type
{
    FEEDER_CONTROL_STOP = 0,
    FEEDER_CONTROL_SPEED,
    FEEDER_CONTROL_ANGLE,
};

typedef struct Struct_Feeder_Input
{
    uint8_t  s1, s2;
    bool     friction_on;
    bool     fire_triggered;
    bool     vision_mode;
    bool     vision_fire;
    float    scroll_value;
    bool     is_keymouse;
    bool     single_shot_allowed;
};

class Class_Feeder_FSM : public Class_FSM
{
public:
    void Init();

    void Update(const Struct_Feeder_Input &input,
                float feeder_current_angle,
                float current_speed,
                float current_iq,
                uint32_t now_ms);

    float   Get_Control_Output();
    uint8_t Get_Control_Type();
    float   Get_Accumulated_Angle();
    float   Get_Single_Shot_Target_Angle();
    float   Get_Manual_Reverse_Target_Angle();

private:
    void Update_Accumulated_Angle(float feeder_current_angle);
    void DetermineFeederModeAndTrigger(const Struct_Feeder_Input &input,
                                       uint8_t &feeder_mode,
                                       uint8_t &trigger_pressed);
    void Enter_Status(uint8_t next_status, uint32_t now_ms);
    void Update_Single_Shot_Phase_Correction();
    float Calculate_Single_Shot_Target() const;
    bool Is_Single_Shot_Finished(float current_speed, uint32_t now_ms);
    bool Is_Manual_Reverse_Finished(float current_speed) const;

private:
    float   control_output = 0.0f;
    uint8_t control_type   = FEEDER_CONTROL_STOP;

    float raw_angle                   = 0.0f;
    float accumulated_angle           = 0.0f;
    float single_shot_target_angle    = 0.0f;
    float manual_reverse_target_angle = 0.0f;
    float single_shot_phase_correction = 0.0f;

    uint8_t last_trigger_pressed  = 0;
    uint8_t current_mode          = FEEDER_MODE_STOP;
    uint8_t current_trigger_pressed = 0;

    uint8_t fwd_armed = 1;
    uint8_t rev_armed = 1;

    uint8_t single_shot_pending   = 0;
    uint8_t manual_reverse_pending = 0;

    uint8_t angle_initialized          = 0;
    uint8_t single_shot_target_locked  = 0;
    uint32_t state_enter_ms            = 0U;
    uint32_t stall_start_ms            = 0U;
    uint8_t  stall_timer_active        = 0U;
    uint8_t manual_reverse_target_locked = 0;

    static constexpr float SINGLE_SHOT_ANGLE = -(60.0 * 51.0f);

    static constexpr float MANUAL_REVERSE_ANGLE = (4.0f * 51.0f);

    static constexpr float SINGLE_SHOT_FINISH_THRESHOLD = 50.0f;

    static constexpr float SINGLE_SHOT_FINISH_SPEED_RPM = 300.0f;

    static constexpr float SINGLE_SHOT_STALL_SPEED_RPM = 50.0f;
    static constexpr uint32_t SINGLE_SHOT_STALL_MS = 50U;

    static constexpr float SINGLE_SHOT_PHASE_CORRECTION_LIMIT = 100.0f;

    static constexpr float FORWARD_SPEED = (50.0f * 10.0f);

    static constexpr uint32_t SINGLE_SHOT_TIMEOUT_MS = 1000U;
    static constexpr uint32_t MANUAL_REVERSE_TIMEOUT_MS = 1000U;

    static constexpr uint32_t SINGLE_SHOT_COOLDOWN_MS = 5000U;

    static constexpr uint32_t SINGLE_SHOT_REMOTE_HOLD_MS = 150U;
    static constexpr uint32_t SINGLE_SHOT_REMOTE_HOLD_TIMEOUT_MS = 300U;
    static constexpr float SINGLE_SHOT_SETTLE_THRESHOLD = 50.0f;
    static constexpr float SINGLE_SHOT_SETTLE_SPEED_RPM = 40.0f;
};

#endif
