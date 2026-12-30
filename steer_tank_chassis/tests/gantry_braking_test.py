"""Exercise the actual gantry task control block with the production FSM and PID."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / 'RtosTask/gantry_task.cpp').read_text(encoding='utf-8')
start = source.index('        const bool online1')
end = source.index('        gantry_2006_motor.sendCAN();', start)
control = source[start:end + len('        gantry_2006_motor.sendCAN();')]
start = source.index('GantryFSM gantry_fsm(')
definitions = source[start:source.index('\nnamespace', start)]
start = source.index('void UpdateGantry2006Pair(')
pair_control = source[start:source.index('\n} // namespace', start)]
harness = r'''
#include <cassert>
#include <cstdint>
#include "fsm/gantry_fsm.hpp"
#include "user/core/Alg/PID/pid.hpp"
DEFINITIONS
void taskENTER_CRITICAL() {}
void taskEXIT_CRITICAL() {}
struct MotorStub {
    bool online[4] = {true, true, true, true};
    float speed[4] = {};
    float angle[4] = {};
    int16_t current[4] = {};
    bool isConnected(int channel, int) { return online[channel - 1]; }
    float getVelocityRpm(int channel) { return speed[channel - 1]; }
    float getAddAngleDeg(int channel) { return angle[channel - 1]; }
    void setCAN(int16_t value, int channel) { current[channel - 1] = value; }
    void sendCAN() {}
} gantry_3508_motor, gantry_2006_motor;
PAIR_CONTROL
struct { bool keyboard_online = true; uint8_t s1 = 3, s2 = 3; } input;
GantryCommand command{true, false, true, 100U};
uint32_t now_tick = 100U;
void step() {
CONTROL
}
void assert_zero_current() {
    assert(gantry_3508_motor.current[0] == 0);
    assert(gantry_3508_motor.current[1] == 0);
}
void assert_zero_2006_current() {
    for (int i = 0; i < 4; ++i) assert(gantry_2006_motor.current[i] == 0);
}
int main() {
    gantry_2006_motor.angle[0] = 11;
    gantry_2006_motor.angle[1] = -23;
    gantry_2006_motor.angle[2] = 55;
    gantry_2006_motor.angle[3] = -66;
    // Releasing either direction must immediately oppose the remaining motion.
    for (bool forward : {true, false}) {
        command = {forward, !forward, true, now_tick};
        gantry_3508_motor.speed[0] = gantry_3508_motor.speed[1] = 0;
        step();
        assert((gantry_3508_motor.current[0] > 0) == forward);
        command.forward = command.reverse = false;
        gantry_3508_motor.speed[0] = gantry_3508_motor.speed[1] = forward ? 60 : -60;
        step();
        assert(gantry_fsm.TargetSpeed(0) == 0);
        assert(gantry_3508_motor.current[0] * gantry_3508_motor.speed[0] < 0);
        assert(gantry_3508_motor.current[1] * gantry_3508_motor.speed[1] < 0);
        step();
        assert(gantry_3508_motor.current[0] * gantry_3508_motor.speed[0] < 0);
    }
    // Clear the motion integral on entry to Stop; no kick when already stationary.
    command = {true, false, true, now_tick};
    gantry_3508_motor.speed[0] = gantry_3508_motor.speed[1] = 0;
    step();
    command.forward = false;
    step();
    assert_zero_current();
    // Simultaneous keys also select zero speed and brake each motor independently.
    command.forward = command.reverse = true;
    gantry_3508_motor.speed[0] = 60;
    gantry_3508_motor.speed[1] = -60;
    step();
    assert(gantry_3508_motor.current[0] < 0 && gantry_3508_motor.current[1] > 0);
    // Loss of authorization must send zero current even while the motor moves.
    input.keyboard_online = false; step(); assert_zero_current();
    input.keyboard_online = true;
    gantry_3508_motor.online[0] = false; step(); assert_zero_current();
    gantry_3508_motor.online[0] = true;
    gantry_3508_motor.online[1] = false; step(); assert_zero_current();
    gantry_3508_motor.online[1] = true;
    command.valid = false; step(); assert_zero_current(); command.valid = true;
    now_tick += 100U; step(); assert_zero_current();

    gantry_3508_motor.angle[0] += GantryTuning::MOTOR_DIRECTION[0] *
                                 (GantryTuning::SYNC_DEADZONE_DEG + 20.0f);
    // A 20-degree excess saturates the correction at the fast gear limit.
    const float lift_correction = GantryTuning::SPEED_RPM * GantryTuning::SYNC_MAX_SPEED_RATIO;
    for (bool forward : {true, false}) {
        command = {forward, !forward, true, now_tick};
        command.fast = true;
        step();
        const float direction = forward ? 1.0f : -1.0f;
        assert(gantry_fsm.TargetSpeed(0) == GantryTuning::MOTOR_DIRECTION[0] *
               (direction * GantryTuning::SPEED_RPM - lift_correction));
        assert(gantry_fsm.TargetSpeed(1) == GantryTuning::MOTOR_DIRECTION[1] *
               (direction * GantryTuning::SPEED_RPM + lift_correction));
    }
    command = {false, false, true, now_tick};
    command.fast = true;
    // Feed different skew into CV and FG; the task must route each pair's own angles.
    gantry_2006_motor.angle[0] += GantryTuning::M2006_CV_MOTOR_DIRECTION[0] *
                                 (GantryTuning::SYNC_DEADZONE_DEG + 20.0f);
    gantry_2006_motor.angle[3] += GantryTuning::M2006_FG_MOTOR_DIRECTION[1] *
                                 (GantryTuning::SYNC_DEADZONE_DEG + 20.0f);
    const float cv_correction = GantryTuning::M2006_CV_SPEED_RPM * GantryTuning::SYNC_MAX_SPEED_RATIO;
    const float fg_correction = GantryTuning::M2006_FG_SPEED_RPM * GantryTuning::SYNC_MAX_SPEED_RATIO;
    for (bool forward : {true, false}) {
        command.m2006_cv_forward = command.m2006_fg_forward = forward;
        command.m2006_cv_reverse = command.m2006_fg_reverse = !forward;
        for (int i = 0; i < 4; ++i) gantry_2006_motor.speed[i] = 0;
        step();
        const float direction = forward ? 1.0f : -1.0f;
        assert(gantry_2006_cv_fsm.TargetSpeed(0) == GantryTuning::M2006_CV_MOTOR_DIRECTION[0] *
               (direction * GantryTuning::M2006_CV_SPEED_RPM - cv_correction));
        assert(gantry_2006_cv_fsm.TargetSpeed(1) == GantryTuning::M2006_CV_MOTOR_DIRECTION[1] *
               (direction * GantryTuning::M2006_CV_SPEED_RPM + cv_correction));
        assert(gantry_2006_fg_fsm.TargetSpeed(0) == GantryTuning::M2006_FG_MOTOR_DIRECTION[0] *
               (direction * GantryTuning::M2006_FG_SPEED_RPM + fg_correction));
        assert(gantry_2006_fg_fsm.TargetSpeed(1) == GantryTuning::M2006_FG_MOTOR_DIRECTION[1] *
               (direction * GantryTuning::M2006_FG_SPEED_RPM - fg_correction));
        command.m2006_cv_forward = command.m2006_fg_forward = false;
        command.m2006_cv_reverse = command.m2006_fg_reverse = false;
        for (int i = 0; i < 4; ++i) {
            const float motor_dir = i < 2 ? GantryTuning::M2006_CV_MOTOR_DIRECTION[i] :
                                           GantryTuning::M2006_FG_MOTOR_DIRECTION[i - 2];
            gantry_2006_motor.speed[i] = direction * motor_dir * 60.0f;
        }
        step();
        for (int i = 0; i < 4; ++i) {
            assert(gantry_2006_motor.current[i] * gantry_2006_motor.speed[i] < 0);
        }
        assert(gantry_2006_cv_fsm.TargetSpeed(0) == 0);
        assert(gantry_2006_fg_fsm.TargetSpeed(0) == 0);
    }
    command.m2006_cv_forward = command.m2006_fg_forward = true;
    for (int i = 0; i < 4; ++i) gantry_2006_motor.speed[i] = 0;
    for (int i = 0; i < 4; ++i) {
        gantry_2006_motor.online[i] = false;
        step();
        const int pair = (i / 2) * 2;
        assert(gantry_2006_motor.current[pair] == 0);
        assert(gantry_2006_motor.current[pair + 1] == 0);
        assert(gantry_2006_motor.current[(pair + 2) % 4] != 0);
        gantry_2006_motor.online[i] = true;
    }
    input.keyboard_online = false; step(); assert_zero_2006_current();
    input.keyboard_online = true;
    command.valid = false; step(); assert_zero_2006_current(); command.valid = true;
    now_tick += 100U; step(); assert_zero_2006_current();

    // On switch changes, ignore both a pending motion command and the reset keyboard command.
    for (int i = 0; i < 4; ++i) gantry_2006_motor.speed[i] = i % 2 ? -60 : 60;
    for (input.s1 = 1; input.s1 <= 3; ++input.s1) {
        for (input.s2 = 1; input.s2 <= 3; ++input.s2) {
            if (input.s1 == 3 && input.s2 == 3) continue;
            for (bool pending : {true, false}) {
                command = {pending, false, pending, now_tick};
                command.m2006_cv_forward = command.m2006_fg_forward = pending;
                step();
                if (input.s1 == 2 && input.s2 == 2) {
                    assert_zero_current();
                    assert_zero_2006_current();
                    continue;
                }
                for (int i = 0; i < 2; ++i) {
                    assert(gantry_fsm.TargetSpeed(i) == 0);
                    assert(gantry_2006_cv_fsm.TargetSpeed(i) == 0);
                    assert(gantry_2006_fg_fsm.TargetSpeed(i) == 0);
                    assert(gantry_3508_motor.current[i] * gantry_3508_motor.speed[i] < 0);
                }
                for (int i = 0; i < 4; ++i)
                    assert(gantry_2006_motor.current[i] * gantry_2006_motor.speed[i] < 0);
            }
        }
    }
    input.s1 = input.s2 = 1;
    input.keyboard_online = false;
    step(); assert_zero_current(); assert_zero_2006_current();
}
'''.replace('DEFINITIONS', definitions).replace('PAIR_CONTROL', pair_control) \
   .replace('CONTROL\n', control + '\n')

with tempfile.TemporaryDirectory() as directory:
    work = Path(directory)
    (work / 'test.cpp').write_text('#include <initializer_list>\n' + harness, encoding='utf-8')
    exe = work / 'test.exe'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', ROOT.as_posix(),
                    (work / 'test.cpp').as_posix(), (ROOT / 'fsm/gantry_fsm.cpp').as_posix(),
                    (ROOT / 'user/core/Alg/PID/pid.cpp').as_posix(), '-o', exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: all three gantry pairs: angle routing, release braking, integral reset and safety zero-current gates')
