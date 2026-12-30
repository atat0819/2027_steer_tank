#include "../fsm/gantry_fsm.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>

void ExpectSpeed(const GantryFSM& fsm, float first, float second)
{
    assert(std::fabs(fsm.TargetSpeed(0) - first) < 0.001f);
    assert(std::fabs(fsm.TargetSpeed(1) - second) < 0.001f);
}

void TestSyncDirectionAndReference()
{
    for (float dir0 : {1.0f, -1.0f})
    {
        for (float dir1 : {1.0f, -1.0f})
        {
            GantryFSM fsm(100.0f, dir0, dir1, 0.5f);
            fsm.Update(true, false, false, 999.0f, -999.0f);
            ExpectSpeed(fsm, 0.0f, 0.0f);
            fsm.Update(false, false, true, 11.0f, -23.0f);
            const float first = 11.0f + dir0 * (GantryTuning::SYNC_DEADZONE_DEG + 20.0f);
            fsm.Update(true, false, true, first, -23.0f);
            ExpectSpeed(fsm, dir0 * 90.0f, dir1 * 110.0f);
            fsm.Update(false, true, true, first, -23.0f);
            ExpectSpeed(fsm, dir0 * -110.0f, dir1 * -90.0f);

            // Neither release, conflicting keys nor temporary control loss resets the reference.
            fsm.Update(false, false, true, first, -23.0f);
            ExpectSpeed(fsm, 0.0f, 0.0f);
            fsm.Update(true, true, true, first, -23.0f);
            ExpectSpeed(fsm, 0.0f, 0.0f);
            fsm.Update(true, false, false, first, -23.0f);
            ExpectSpeed(fsm, 0.0f, 0.0f);
            fsm.Update(true, false, true, first, -23.0f);
            ExpectSpeed(fsm, dir0 * 90.0f, dir1 * 110.0f);

            const float second = -23.0f + dir1 * (GantryTuning::SYNC_DEADZONE_DEG + 20.0f);
            fsm.Update(true, false, true, 11.0f, second);
            ExpectSpeed(fsm, dir0 * 110.0f, dir1 * 90.0f);
            fsm.Update(false, true, true, 11.0f, second);
            ExpectSpeed(fsm, dir0 * -90.0f, dir1 * -110.0f);
        }
    }
}

void TestSyncDeadbandAndLimits()
{
    GantryFSM fsm(100.0f, 1.0f, 1.0f, 0.5f);
    fsm.Update(false, false, true, 0.0f, 0.0f);
    for (float error : {-GantryTuning::SYNC_DEADZONE_DEG, 0.0f, GantryTuning::SYNC_DEADZONE_DEG})
    {
        fsm.Update(true, false, true, error, 0.0f);
        ExpectSpeed(fsm, 100.0f, 100.0f);
    }
    fsm.Update(true, false, true, GantryTuning::SYNC_DEADZONE_DEG + 0.2f, 0.0f);
    ExpectSpeed(fsm, 99.9f, 100.1f);
    const float limit = 100.0f * GantryTuning::SYNC_MAX_SPEED_RATIO;
    for (float direction : {1.0f, -1.0f})
    {
        fsm.Update(true, false, true, direction * 100000.0f, 0.0f);
        ExpectSpeed(fsm, 100.0f - direction * limit, 100.0f + direction * limit);
        assert(fsm.TargetSpeed(0) > 0.0f && fsm.TargetSpeed(1) > 0.0f);
        fsm.Update(false, true, true, direction * 100000.0f, 0.0f);
        ExpectSpeed(fsm, -100.0f - direction * limit, -100.0f + direction * limit);
        assert(fsm.TargetSpeed(0) < 0.0f && fsm.TargetSpeed(1) < 0.0f);
    }
    assert(fsm.TargetSpeed(2) == 0.0f);

    GantryFSM disabled_sync(100.0f, 1.0f, -1.0f, 0.0f);
    disabled_sync.Update(false, false, true, 0.0f, 0.0f);
    disabled_sync.Update(true, false, true, 100000.0f, 0.0f);
    ExpectSpeed(disabled_sync, 100.0f, -100.0f);
}

void TestIndependentGainsAndReferences()
{
    GantryFSM first(100.0f, 1.0f, 1.0f, 0.1f);
    GantryFSM second(100.0f, 1.0f, 1.0f, 0.2f);
    GantryFSM third(100.0f, 1.0f, 1.0f, 0.3f);
    first.Update(false, false, true, 10.0f, -10.0f);
    second.Update(false, false, true, 20.0f, -20.0f);
    third.Update(false, false, true, 30.0f, -30.0f);
    const float mismatch = GantryTuning::SYNC_DEADZONE_DEG + 20.0f;
    first.Update(true, false, true, 10.0f + mismatch, -10.0f);
    second.Update(true, false, true, 20.0f + mismatch, -20.0f);
    third.Update(true, false, true, 30.0f + mismatch, -30.0f);
    ExpectSpeed(first, 98.0f, 102.0f);
    ExpectSpeed(second, 96.0f, 104.0f);
    ExpectSpeed(third, 94.0f, 106.0f);
}

int main()
{
    GantryCommand command{};
    assert(!IsGantryCommandFresh(command, 100U));
    command = {true, false, true, 100U};
    assert(IsGantryCommandFresh(command, 100U));
    assert(IsGantryCommandFresh(command, 199U));
    assert(!IsGantryCommandFresh(command, 200U));
    command.valid = false;
    assert(!IsGantryCommandFresh(command, 101U));
    command = {true, false, true, 0xfffffff0U};
    assert(IsGantryCommandFresh(command, 5U));
    GantryFSM fsm;
    fsm.Update(true, false, true, 0.0f, 0.0f);
    assert(fsm.TargetSpeed(0) == GantryTuning::SPEED_RPM);
    assert(fsm.GetState() == GantryFSM::State::Forward);
    assert(fsm.TargetSpeed(0) > 0 && fsm.TargetSpeed(1) > 0);
    fsm.Update(false, true, true, 0.0f, 0.0f);
    assert(fsm.GetState() == GantryFSM::State::Reverse);
    assert(fsm.TargetSpeed(0) < 0 && fsm.TargetSpeed(1) < 0);
    fsm.Update(true, true, true, 0.0f, 0.0f);
    assert(fsm.TargetSpeed(0) == 0 && fsm.TargetSpeed(1) == 0);
    fsm.Update(false, false, true, 0.0f, 0.0f);
    assert(fsm.GetState() == GantryFSM::State::Stop);
    fsm.Update(true, false, false, 0.0f, 0.0f);
    assert(fsm.TargetSpeed(0) == 0 && fsm.TargetSpeed(1) == 0);

    GantryFSM cv_fsm(GantryTuning::M2006_CV_SPEED_RPM,
                     GantryTuning::M2006_CV_MOTOR_DIRECTION[0],
                     GantryTuning::M2006_CV_MOTOR_DIRECTION[1]);
    cv_fsm.Update(true, false, true, 0.0f, 0.0f);
    assert(cv_fsm.GetState() == GantryFSM::State::Forward);
    ExpectSpeed(cv_fsm, GantryTuning::M2006_CV_SPEED_RPM * GantryTuning::M2006_CV_MOTOR_DIRECTION[0],
                GantryTuning::M2006_CV_SPEED_RPM * GantryTuning::M2006_CV_MOTOR_DIRECTION[1]);
    cv_fsm.Update(false, true, true, 0.0f, 0.0f);
    assert(cv_fsm.GetState() == GantryFSM::State::Reverse);
    ExpectSpeed(cv_fsm, -GantryTuning::M2006_CV_SPEED_RPM * GantryTuning::M2006_CV_MOTOR_DIRECTION[0],
                -GantryTuning::M2006_CV_SPEED_RPM * GantryTuning::M2006_CV_MOTOR_DIRECTION[1]);

    GantryFSM fg_fsm(GantryTuning::M2006_FG_SPEED_RPM, 1.0f, -1.0f);
    fg_fsm.Update(true, false, true, 0.0f, 0.0f);
    assert(fg_fsm.GetState() == GantryFSM::State::Forward);
    ExpectSpeed(fg_fsm, GantryTuning::M2006_FG_SPEED_RPM, -GantryTuning::M2006_FG_SPEED_RPM);
    fg_fsm.Update(false, true, true, 0.0f, 0.0f);
    assert(fg_fsm.GetState() == GantryFSM::State::Reverse);
    ExpectSpeed(fg_fsm, -GantryTuning::M2006_FG_SPEED_RPM, GantryTuning::M2006_FG_SPEED_RPM);
    fg_fsm.Update(true, true, true, 0.0f, 0.0f);
    assert(fg_fsm.TargetSpeed(0) == 0.0f && fg_fsm.TargetSpeed(1) == 0.0f);
    for (float rpm : {GantryTuning::SPEED_RPM, GantryTuning::M2006_CV_SPEED_RPM, GantryTuning::M2006_FG_SPEED_RPM})
    {
        GantryFSM pair(rpm, -1.0f, 1.0f);
        const float fine = rpm * 0.2f;
        pair.Update(true, false, true, 0, 0, false);
        ExpectSpeed(pair, -fine, fine);
        pair.Update(true, false, true, 0, 0, true);
        ExpectSpeed(pair, -rpm, rpm);
        pair.Update(false, true, true, 0, 0, false);
        ExpectSpeed(pair, fine, -fine);
        pair.Update(true, false, true, -1000, 0, false);
        const float limit = fine * GantryTuning::SYNC_MAX_SPEED_RATIO;
        ExpectSpeed(pair, -(fine - limit), fine + limit);
    }
    TestSyncDirectionAndReference();
    TestSyncDeadbandAndLimits();
    TestIndependentGainsAndReferences();
}
