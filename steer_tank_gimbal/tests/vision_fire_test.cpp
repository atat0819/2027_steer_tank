#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <stdint.h>

#define DT7_HPP
namespace BSP::REMOTE_CONTROL
{
class RemoteController
{
public:
    enum { UP = 1, DOWN = 2, MIDDLE = 3 };
};
}

static uint32_t fake_tick = 0U;
extern "C" uint32_t HAL_GetTick(void) { return fake_tick; }

#include "../user/core/Alg/FSM/alg_fsm.cpp"
#include "../feeder_fsm/feeder_fsm.cpp"
#include "../feeder_fsm/friction_fsm.cpp"
#include "../communication_between_boards/vision_target.cpp"

namespace
{
using Remote = BSP::REMOTE_CONTROL::RemoteController;
constexpr float kSingleShotAngle = -(60.0f * 51.0f);

void BuildVisionFrame(uint8_t *frame, uint8_t mode, float pitch_angle = 0.1f)
{
    memset(frame, 0, BoardLink::kVisionSize);
    frame[0] = 'S';
    frame[1] = 'P';
    frame[2] = mode;
    frame[3] = 0;
    memcpy(frame + 16, &pitch_angle, 4);
    BoardLink::put16(frame + 28, BoardLink::crc16(frame, 28));
}

bool ApproxEqual(float a, float b, float eps = 1e-2f)
{
    return std::fabs(a - b) <= eps;
}

void Step(Class_Feeder_FSM &fsm, const Struct_Feeder_Input &input, float angle,
          float speed, uint32_t &now_ms, uint32_t dt_ms = 2U)
{
    now_ms += dt_ms;
    fsm.Update(input, angle, speed, 0.0f, now_ms);
}

void RunSettleCooldownMs(Class_Feeder_FSM &fsm, const Struct_Feeder_Input &input, float angle,
                         uint32_t &now_ms, uint32_t expected_ms = 150U,
                         float speed = 0.0f, uint32_t dt_ms = 2U)
{
    uint32_t elapsed = 0U;
    while (elapsed + dt_ms < expected_ms)
    {
        Step(fsm, input, angle, speed, now_ms, dt_ms);
        elapsed += dt_ms;
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
        assert(fsm.Get_Control_Type() == FEEDER_CONTROL_ANGLE);
    }
    Step(fsm, input, angle, speed, now_ms, dt_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);
}

void TestVisionFireCommandHelper()
{
    BSP::Vision::VisionTarget target;
    uint8_t frame[BoardLink::kVisionSize];

    // mode=2 fresh & valid -> true
    fake_tick = 100U;
    BuildVisionFrame(frame, BSP::Vision::VisionTarget::MODE_FIRE);
    target.ParseRxData(frame, sizeof(frame));
    assert(target.GetSnapshot().IsFireCommand());

    // mode=2 aged >= 100ms -> false
    fake_tick = 200U;
    assert(!target.GetSnapshot().IsFireCommand());

    // mode=1 fresh -> false
    BuildVisionFrame(frame, BSP::Vision::VisionTarget::MODE_TRACK);
    target.ParseRxData(frame, sizeof(frame));
    assert(target.GetSnapshot().valid && target.GetSnapshot().fresh);
    assert(!target.GetSnapshot().IsFireCommand());

    // mode=0 fresh -> false
    BuildVisionFrame(frame, BSP::Vision::VisionTarget::MODE_NONE);
    target.ParseRxData(frame, sizeof(frame));
    assert(!target.GetSnapshot().IsFireCommand());

    // mode=2 with bad CRC -> ignored, previous mode=0 stays invalid
    BuildVisionFrame(frame, BSP::Vision::VisionTarget::MODE_FIRE);
    frame[10] ^= 0x01;
    target.ParseRxData(frame, sizeof(frame));
    assert(!target.GetSnapshot().IsFireCommand());

    // mode=2 with non-finite payload -> rejected
    BuildVisionFrame(frame, BSP::Vision::VisionTarget::MODE_FIRE,
                     std::numeric_limits<float>::quiet_NaN());
    target.ParseRxData(frame, sizeof(frame));
    assert(!target.GetSnapshot().IsFireCommand());
}

void TestKeyMouseVisionContinuousSettleCooldownAndPhaseCorrection()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 1000U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = true;
    input.vision_fire = true;
    input.single_shot_allowed = true;

    // Shot 1 starts immediately (control_output updates on the next call in FEEDER_SINGLE_SHOT)
    float angle = 0.0f;
    Step(fsm, input, angle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, angle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    assert(ApproxEqual(fsm.Get_Control_Output(), kSingleShotAngle));

    // Finish Shot 1 with a small overshoot (-30 deg): enters FEEDER_SINGLE_COOLDOWN
    angle = kSingleShotAngle - 30.0f;
    Step(fsm, input, angle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);

    // Holds angle control until 150 ms elapsed (independent of call frequency)
    RunSettleCooldownMs(fsm, input, angle, now_ms, 150U, 0.0f, 2U);

    // Next cycle starts Shot 2 immediately with phase correction compensating -30 deg overshoot
    Step(fsm, input, angle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, angle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    assert(ApproxEqual(fsm.Get_Control_Output(), 2.0f * kSingleShotAngle));
}

void TestVisionCooldownTimeoutExit()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 500U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = true;
    input.vision_fire = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);

    // Finish Shot 1 at speed 100 rpm (> 40 rpm settle threshold) -> enters cooldown
    Step(fsm, input, kSingleShotAngle, 100.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);

    // Exits on 300 ms timeout even if speed stays above 40 rpm
    RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 300U, 100.0f, 2U);
}

void TestKeyMouseVisionBlocksManualAndChecksFriction()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 0U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = true;
    input.vision_fire = false;
    input.fire_triggered = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    input.friction_on = false;
    input.vision_fire = true;
    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);
    assert(fsm.Get_Control_Type() == FEEDER_CONTROL_STOP);
}

void TestHeatLimitGatingInVisionMode()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 0U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = true;
    input.vision_fire = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);

    input.single_shot_allowed = false;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 150U, 0.0f, 2U);

    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    input.vision_fire = false;
    input.single_shot_allowed = true;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    input.vision_fire = true;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    assert(ApproxEqual(fsm.Get_Control_Output(), 2.0f * kSingleShotAngle));
}

void TestRemoteVisionModeSuppressesForwardAllowsReverse()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 0U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::UP;
    input.s2 = Remote::UP;
    input.is_keymouse = false;
    input.vision_mode = true;
    input.vision_fire = false;
    input.scroll_value = 1.0f;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    input.s2 = Remote::MIDDLE;
    input.vision_mode = false;
    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    input.scroll_value = 0.0f;
    Step(fsm, input, 0.0f, 0.0f, now_ms);
    input.scroll_value = 1.0f;
    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);

    input.s2 = Remote::UP;
    input.vision_mode = true;
    input.vision_fire = true;
    input.scroll_value = 0.0f;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 150U, 0.0f, 2U);

    input.scroll_value = -1.0f;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_MANUAL_REVERSE);
}

void TestRemoteVisionContinuousAndManualCooldownPreserved()
{
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = 0U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::UP;
    input.s2 = Remote::UP;
    input.is_keymouse = false;
    input.vision_mode = true;
    input.vision_fire = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 150U, 0.0f, 2U);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);

    // Manual KeyMouse mode with held trigger stays in FEEDER_SINGLE_COOLDOWN until 5000 ms
    fsm.Init();
    now_ms = 100U;
    input = {};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = false;
    input.fire_triggered = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    for (uint32_t elapsed = 0U; elapsed < 310U; elapsed += 2U)
    {
        Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, 2U);
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    }

    // Switching vision_mode=true once >= 150 ms settled exits immediately
    input.vision_mode = true;
    input.vision_fire = false;
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);

    // Manual anti-hold cooldown exits cleanly at 5000 ms
    fsm.Init();
    now_ms = 0U;
    input.vision_mode = false;
    Step(fsm, input, 0.0f, 0.0f, now_ms);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, 4999U);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, 1U);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_STOP);
}

void TestFrequencyIndependenceAndWrapAround()
{
    for (uint32_t dt_ms : {2U, 5U, 10U})
    {
        Class_Feeder_FSM fsm;
        fsm.Init();
        uint32_t now_ms = 2000U;

        Struct_Feeder_Input input{};
        input.s1 = Remote::MIDDLE;
        input.s2 = Remote::MIDDLE;
        input.is_keymouse = true;
        input.friction_on = true;
        input.vision_mode = true;
        input.vision_fire = true;
        input.single_shot_allowed = true;

        // 150 ms settle cooldown identical at 500 Hz (2ms), 200 Hz (5ms), 100 Hz (10ms)
        Step(fsm, input, 0.0f, 0.0f, now_ms, dt_ms);
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
        Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, dt_ms);
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
        RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 150U, 0.0f, dt_ms);

        // 50 ms stall detection identical across call periods
        Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, dt_ms);
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
        uint32_t stall_elapsed = 0U;
        Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, dt_ms); // starts stall timer
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
        while (stall_elapsed + dt_ms < 50U)
        {
            Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, dt_ms);
            stall_elapsed += dt_ms;
            assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
        }
        Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, dt_ms);
        assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);

        // Friction starting timer is 1000 ms regardless of call period
        Class_Friction_FSM friction;
        friction.Init();
        Struct_Friction_Input f_in{};
        f_in.s1 = Remote::MIDDLE;
        f_in.s2 = Remote::MIDDLE;
        f_in.is_keymouse = true;
        f_in.friction_on = true;

        uint32_t f_now = 100U;
        friction.Update(f_in, 4150.0f, 4150.0f, 4150.0f, f_now);
        assert(friction.Get_Now_Status_Serial() == FRICTION_STARTING);
        uint32_t f_elapsed = 0U;
        while (f_elapsed + dt_ms < 1000U)
        {
            f_now += dt_ms;
            f_elapsed += dt_ms;
            friction.Update(f_in, 4150.0f, 4150.0f, 4150.0f, f_now);
            assert(friction.Get_Now_Status_Serial() == FRICTION_STARTING);
        }
        f_now += dt_ms;
        friction.Update(f_in, 4150.0f, 4150.0f, 4150.0f, f_now);
        assert(friction.Get_Now_Status_Serial() == FRICTION_READY);
    }

    // uint32_t wrap-around safety across UINT32_MAX -> 0
    Class_Feeder_FSM fsm;
    fsm.Init();
    uint32_t now_ms = std::numeric_limits<uint32_t>::max() - 60U;

    Struct_Feeder_Input input{};
    input.s1 = Remote::MIDDLE;
    input.s2 = Remote::MIDDLE;
    input.is_keymouse = true;
    input.friction_on = true;
    input.vision_mode = true;
    input.vision_fire = true;
    input.single_shot_allowed = true;

    Step(fsm, input, 0.0f, 0.0f, now_ms, 2U);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_SHOT);
    Step(fsm, input, kSingleShotAngle, 0.0f, now_ms, 2U);
    assert(fsm.Get_Now_Status_Serial() == FEEDER_SINGLE_COOLDOWN);
    RunSettleCooldownMs(fsm, input, kSingleShotAngle, now_ms, 150U, 0.0f, 2U);
}
void TestFrictionDirections()
{
    Struct_Friction_Input input{};
    input.is_keymouse = true;
    input.friction_on = true;
    for (float left : {-1.0f, 1.0f})
    for (float right : {-1.0f, 1.0f})
    for (float bottom : {-1.0f, 1.0f})
    {
        left_friction_direction = left;
        right_friction_direction = right;
        bottom_friction_direction = bottom;
        Class_Friction_FSM friction;
        friction.Init();
        friction.Update(input, 0.0f, 0.0f, 0.0f, 0U);
        friction.Update(input, 0.0f, 0.0f, 0.0f, 2U);
        assert(friction.Get_Left_Control_Output() == left * 4150.0f);
        assert(friction.Get_Right_Control_Output() == right * 4150.0f);
        assert(friction.Get_Bottom_Control_Output() == bottom * 4150.0f);
        for (unsigned wrong = 0; wrong < 3; ++wrong)
        {
            float speeds[] = {left * 4150.0f, right * 4150.0f, bottom * 4150.0f};
            speeds[wrong] *= -1.0f;
            friction.Update(input, speeds[0], speeds[1], speeds[2], 1000U);
            assert(!friction.Is_Ready());
        }
        friction.Update(input, left * 4150.0f, right * 4150.0f, bottom * 4150.0f, 1000U);
        assert(friction.Is_Ready());
        friction.Update(input, left * 4150.0f, right * 4150.0f, bottom * 4150.0f, 1002U);
        assert(friction.Get_Left_Control_Output() == left * 4150.0f);
        assert(friction.Get_Right_Control_Output() == right * 4150.0f);
        assert(friction.Get_Bottom_Control_Output() == bottom * 4150.0f);
        friction.Update(input, left * 4149.0f, right * 4150.0f, bottom * 4150.0f, 1004U);
        assert(!friction.Is_Ready());
        input.friction_on = false;
        friction.Update(input, 0.0f, 0.0f, 0.0f, 1006U);
        assert(friction.Get_Left_Control_Output() == 0.0f);
        assert(friction.Get_Right_Control_Output() == 0.0f);
        assert(friction.Get_Bottom_Control_Output() == 0.0f);
        input.friction_on = true;
    }
    left_friction_direction = right_friction_direction = bottom_friction_direction = 1.0f;
}
} // namespace

int main()
{
    TestVisionFireCommandHelper();
    TestKeyMouseVisionContinuousSettleCooldownAndPhaseCorrection();
    TestVisionCooldownTimeoutExit();
    TestKeyMouseVisionBlocksManualAndChecksFriction();
    TestHeatLimitGatingInVisionMode();
    TestRemoteVisionModeSuppressesForwardAllowsReverse();
    TestRemoteVisionContinuousAndManualCooldownPreserved();
    TestFrequencyIndependenceAndWrapAround();
    TestFrictionDirections();
    return 0;
}
