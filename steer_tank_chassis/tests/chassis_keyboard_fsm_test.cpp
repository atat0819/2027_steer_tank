#include "../fsm/chassis_keyboard_fsm.hpp"
#include <assert.h>

namespace
{
void establish_idle(ChassisKeyboardFSM &fsm)
{
    fsm.Init();
    fsm.Update(0U, true, true, 0U);
    fsm.Update(0U, true, true, ChassisKeyboardFSM::KEY_DEBOUNCE_MS);
}

void test_motion_and_input_loss()
{
    ChassisKeyboardFSM fsm;
    establish_idle(fsm);
    fsm.Update(ChassisKeyboardFSM::KEY_W | ChassisKeyboardFSM::KEY_A, true, true, 21U);
    fsm.Update(ChassisKeyboardFSM::KEY_W | ChassisKeyboardFSM::KEY_A, true, true, 41U);
    assert(fsm.GetCommand().vx == 1.0f && fsm.GetCommand().vy == -1.0f);
    fsm.Update(0U, true, false, 42U);
    assert(!fsm.GetCommand().valid && fsm.GetCommand().vx == 0.0f);
}
}

void test_gantry_speed_selection()
{
    using Keys = ChassisKeyboardFSM;
    const uint16_t directions[] = {Keys::KEY_Z, Keys::KEY_X, Keys::KEY_C, Keys::KEY_V, Keys::KEY_F, Keys::KEY_G};
    for (auto key : directions)
    {
        ChassisKeyboardFSM fsm;
        establish_idle(fsm);
        auto moving = [&fsm]() {
            const auto& cmd = fsm.GetCommand();
            return cmd.gantry_forward || cmd.gantry_reverse || cmd.gantry_2006_cv_forward ||
                   cmd.gantry_2006_cv_reverse || cmd.gantry_2006_fg_forward || cmd.gantry_2006_fg_reverse;
        };
        fsm.Update(key, true, true, 21U);
        fsm.Update(key, true, true, 41U);
        assert(moving() && !fsm.GetCommand().gantry_fast);
        fsm.Update(key | Keys::KEY_SHIFT, true, true, 42U);
        assert(moving() && !fsm.GetCommand().gantry_fast);
        fsm.Update(key | Keys::KEY_SHIFT, true, true, 62U);
        assert(moving() && fsm.GetCommand().gantry_fast);
        fsm.Update(key, true, true, 63U);
        assert(moving() && !fsm.GetCommand().gantry_fast);
        fsm.Update(0U, true, true, 64U);
        assert(!moving());
    }
}

void test_gantry_hold_keys_stop_on_release_or_conflict()
{
    ChassisKeyboardFSM fsm;
    establish_idle(fsm);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_Z, true, true, 21U);
    assert(!fsm.GetCommand().gantry_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_Z, true, true, 41U);
    assert(fsm.GetCommand().gantry_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_Z | ChassisKeyboardFSM::KEY_X, true, true, 42U);
    assert(!fsm.GetCommand().gantry_forward && !fsm.GetCommand().gantry_reverse);
    fsm.Update(0U, true, true, 43U);
    assert(!fsm.GetCommand().gantry_forward && !fsm.GetCommand().gantry_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_X, true, true, 64U);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_X, true, true, 84U);
    assert(fsm.GetCommand().gantry_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT, true, true, 85U);
    assert(!fsm.GetCommand().gantry_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_X, true, false, 86U);
    assert(!fsm.GetCommand().gantry_reverse);
}

void test_gantry_2006_hold_keys_stop_on_release_or_conflict()
{
    ChassisKeyboardFSM fsm;
    establish_idle(fsm);

    // C/V 控制组
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_C, true, true, 21U);
    assert(!fsm.GetCommand().gantry_2006_cv_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_C, true, true, 41U);
    assert(fsm.GetCommand().gantry_2006_cv_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_C | ChassisKeyboardFSM::KEY_V, true, true, 42U);
    assert(!fsm.GetCommand().gantry_2006_cv_forward && !fsm.GetCommand().gantry_2006_cv_reverse);
    fsm.Update(0U, true, true, 43U);
    assert(!fsm.GetCommand().gantry_2006_cv_forward && !fsm.GetCommand().gantry_2006_cv_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_V, true, true, 64U);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_V, true, true, 84U);
    assert(fsm.GetCommand().gantry_2006_cv_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT, true, true, 85U);
    assert(!fsm.GetCommand().gantry_2006_cv_reverse);

    // F/G 控制组，同时确认与 Z/X、C/V 互不干扰
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_Z | ChassisKeyboardFSM::KEY_F, true, true, 106U);
    assert(!fsm.GetCommand().gantry_2006_fg_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_Z | ChassisKeyboardFSM::KEY_F, true, true, 126U);
    assert(fsm.GetCommand().gantry_forward && fsm.GetCommand().gantry_2006_fg_forward &&
           !fsm.GetCommand().gantry_2006_cv_forward);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_F | ChassisKeyboardFSM::KEY_G, true, true, 127U);
    assert(!fsm.GetCommand().gantry_2006_fg_forward && !fsm.GetCommand().gantry_2006_fg_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_G, true, true, 148U);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_G, true, true, 168U);
    assert(fsm.GetCommand().gantry_2006_fg_reverse);
    fsm.Update(0U, true, true, 169U);
    assert(!fsm.GetCommand().gantry_2006_fg_reverse);
    fsm.Update(ChassisKeyboardFSM::KEY_SHIFT | ChassisKeyboardFSM::KEY_G, true, false, 170U);
    assert(!fsm.GetCommand().gantry_2006_fg_reverse);
}

int main()
{
    test_gantry_speed_selection();
    test_gantry_hold_keys_stop_on_release_or_conflict();
    test_gantry_2006_hold_keys_stop_on_release_or_conflict();
    test_motion_and_input_loss();
    return 0;
}
