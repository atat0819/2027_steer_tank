"""Verify switch selection and Yaw-feedback-gated chassis spin."""
from pathlib import Path
import subprocess
import tempfile
from run_swerve_tests import CXX

ROOT = Path(__file__).resolve().parents[1]
task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8-sig")
spin_update = task.split("const ImageYawFeedback image_yaw = GetImageYawFeedback();")[1].split("chassis_gyro_active =")[0]
assert "transfer_image_fsm.Get_State() == TRANSFER_IMAGE_TARGET_HOLD && image_yaw.ready," in spin_update
header = (ROOT / "fsm/chassis_fsm.hpp").read_text(encoding="utf-8-sig")
source = (ROOT / "fsm/chassis_fsm.cpp").read_text(encoding="utf-8-sig")
assert "rotation_mode" not in header + source, "use one current mode for switch selection and yaw output"
assert "CHASSIS_GYRO_SPIN" in header + source, "add the Yaw-feedback-gated gyro state"
assert header.count("void StateUpdate(") == 1, "use one switch update function"
assert header.count("float Get_wz_cmd(") == 1, "use one yaw output function"
task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8-sig")
harness = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include "fsm/chassis_fsm.hpp"
#include "fsm/transfer_image_fsm.hpp"
#include "fsm/control_input_selector.hpp"
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

uint32_t tick = 100;
uint32_t HAL_GetTick() { return tick; }
constexpr float MAX_WZ = 2.5f;
static_assert(CHASSIS_STOP == 0 && CHASSIS_FOLLOW_GIMBAL == 1 && CHASSIS_NOT_FOLLOW == 2);
static_assert(CHASSIS_MODE_COUNT == 6 && CHASSIS_MODE_COUNT <= STATUS_MAX);

Enum_Chassis_Mode expected_mode(uint8_t s1, uint8_t s2, bool online, bool keyboard_valid) {
    if (!online || s1 < 1 || s1 > 3 || s2 < 1 || s2 > 3 || (s1 == 2 && s2 == 2))
        return CHASSIS_STOP;
    if (s1 == 3 && s2 == 3)
        return keyboard_valid ? CHASSIS_MOUSE_ROTATE : CHASSIS_STOP;
    return CHASSIS_JOYSTICK_ROTATE;
}

void near(float actual, float expected) {
    assert(std::fabs(actual - expected) < 0.00001f);
}

void check_transfer_spin() {
    Chassis_FSM f;
    f.Init();
    f.StateUpdate(3,3,true,true,false,false);
    f.StateUpdate(3,3,true,true,false,true);
    f.StateUpdate(3,3,true,true,true,true);
    assert(f.Get_Mode()==CHASSIS_MOUSE_ROTATE); // 自旋条件未满足时按键不缓存。
    f.StateUpdate(3,3,true,true,true,false);
    f.StateUpdate(3,3,true,true,true,true);
    assert(f.Get_Mode()==CHASSIS_GYRO_SPIN);
    assert(f.Get_wz_cmd(0,0,32767,2.5f)==4.f);
    assert(f.Get_wz_cmd(0,0,32767,2.5f,true)==4.f); // RMB does not stop gyro spin.
    assert(f.Get_wz_limit(2.5f)==4.f);
    float spin[] = {0, 0, 4};
    f.Apply_Gyro_Offset(spin);
    near(spin[0], 0.93168f);
    near(spin[1], 0.24352f);
    float moving[] = {1, -1, 3};
    f.Apply_Gyro_Offset(moving);
    near(moving[0] - moving[2] * 0.23292f, 1);
    near(moving[1] - moving[2] * 0.06088f, -1);
    f.StateUpdate(3,3,true,true,true,true);
    assert(f.Get_Mode()==CHASSIS_GYRO_SPIN); // 长按不反复切换。
    f.StateUpdate(3,3,true,true,true,false);
    f.StateUpdate(3,3,true,true,true,true);
    assert(f.Get_Mode()==CHASSIS_MOUSE_ROTATE);
    float normal[] = {1, -1, 2};
    f.Apply_Gyro_Offset(normal);
    near(normal[0], 1);
    near(normal[1], -1);
    f.StateUpdate(3,3,true,true,true,false);
    f.StateUpdate(3,3,true,true,true,true);
    f.StateUpdate(3,3,true,true,false,true);
    assert(f.Get_Mode()==CHASSIS_MOUSE_ROTATE);
    f.StateUpdate(3,3,false,false,true,true);
    assert(f.Get_Mode()==CHASSIS_STOP);
    f.StateUpdate(3,3,true,true,true,true);
    assert(f.Get_Mode()==CHASSIS_MOUSE_ROTATE); // 重入同步Ctrl。
    Class_Transfer_Image_FSM servo;
    servo.Init();
    servo.Update(true,true,false,0);
    servo.Update(true,true,true,1);
    servo.Mark_Command_Sent(1);
    servo.Update(true,true,false,1001);
    assert(servo.Get_State()==TRANSFER_IMAGE_TARGET_HOLD);
    servo.Update(true,true,true,1001,true);
    assert(servo.Get_Target_Angle()==Class_Transfer_Image_FSM::TARGET_ANGLE_DEG); // 自旋期间B被忽略。
    servo.Update(true,true,true,1001,false);
    assert(servo.Get_Target_Angle()==Class_Transfer_Image_FSM::TARGET_ANGLE_DEG); // 退出不补执行B。
    servo.Update(true,true,false,1001,false);
    servo.Update(true,true,true,1001,false);
    assert(servo.Get_Target_Angle()==0);
}

int main() {
    check_transfer_spin();
    Chassis_FSM fsm(8, 0, 0, 100, 25, 2.5f);
    fsm.Init();
    assert(fsm.Get_Mode() == CHASSIS_STOP);
    for (bool online : {false, true}) {
        for (uint8_t s1 = 0; s1 <= 4; ++s1) {
            for (uint8_t s2 = 0; s2 <= 4; ++s2) {
                for (bool keyboard_valid : {false, true}) {
                    const auto mode = expected_mode(s1, s2, online, keyboard_valid);
                    fsm.StateUpdate(s1, s2, online, keyboard_valid);
                    assert(fsm.Get_Mode() == mode && fsm.Get_Now_Status_Serial() == mode);
                    for (float stick : {-1.f, -.5f, -.0015f, 0.f, .12345678f, .5f, 1.f}) {
                        for (int16_t mouse : {int16_t(-32768), int16_t(-1), int16_t(0),
                                              int16_t(1), int16_t(32767)}) {
                            const float expected = mode == CHASSIS_STOP ? 0 :
                                mode == CHASSIS_MOUSE_ROTATE ?
                                    (std::abs(mouse) <= 6 ? 0.0f :
                                     -static_cast<float>(mouse) * (1.0f * M_PI / 180.0f)) :
                                -stick * MAX_WZ;
                            assert(fsm.Get_wz_cmd(.2f, stick, mouse, MAX_WZ) == expected);
                        }
                    }
                }
            }
        }
    }
    // The dead zone is inclusive and larger inputs retain their conversion.
    fsm.StateUpdate(3, 3, true, true);
    for (int count = -32768; count <= 32767; ++count) {
        const float expected = std::abs(count) <= 6 ? 0.0f :
            -static_cast<float>(count) * (1.0f * M_PI / 180.0f);
        const float actual = fsm.Get_wz_cmd(0, 1, static_cast<int16_t>(count), MAX_WZ);
        assert(actual == expected);
        assert(fsm.Get_wz_cmd(0, 1, static_cast<int16_t>(count), MAX_WZ, true) == 0);
        assert(std::clamp(actual, -MAX_WZ, MAX_WZ) == std::clamp(expected, -MAX_WZ, MAX_WZ));
    }
    // Keyboard unavailable/expired: no joystick fallback in double-middle mode.
    fsm.StateUpdate(3, 3, true, false);
    assert(fsm.Get_Mode() == CHASSIS_STOP);
    assert(fsm.Get_wz_cmd(0, 1, 32767, MAX_WZ) == 0);
    // STOP wins even if stale manual inputs remain nonzero.
    fsm.StateUpdate(2, 2, true, true);
    assert(fsm.Get_Mode() == CHASSIS_STOP);
    assert(fsm.Get_wz_cmd(0, 1, 32767, MAX_WZ) == 0);
    fsm.StateUpdate(3, 3, false, true);
    assert(fsm.Get_wz_cmd(0, 1, 32767, MAX_WZ) == 0);
    fsm.StateUpdate(1, 1, true, false);
    fsm.TIM_Calculate_PeriodElapsedCallback();
    fsm.StateUpdate(1, 2, true, false);
    assert(fsm.Status[CHASSIS_JOYSTICK_ROTATE].Count_Time == 1);
    near(fsm.Get_wz_cmd(0, .5f, 32767, MAX_WZ), -1.25f);
    near(fsm.Get_wz_cmd(0, .5f, 32767, MAX_WZ, true), -1.25f); // Remote stick unaffected.
    fsm.StateUpdate(3, 3, true, true);
    assert(fsm.Status[CHASSIS_JOYSTICK_ROTATE].Count_Time == 0);
    near(fsm.Get_wz_cmd(.2f, 1, 10, MAX_WZ), -10.f * M_PI / 180.f);
    // RMB routes mouse X to camera Yaw; releasing restores chassis mouse turning.
    near(fsm.Get_wz_cmd(.2f, 1, 10, MAX_WZ, true), 0);
    near(fsm.Get_wz_cmd(.2f, 1, 10, MAX_WZ, false), -10.f * M_PI / 180.f);
    // Retain the existing follow PID without selecting it in the switch map.
    near(fsm.Get_follow_wz_cmd(.2f), 1.6f);
    near(fsm.Get_follow_wz_cmd(.02f), 0);
    near(fsm.Get_follow_wz_cmd(1.f), 4.f);
    fsm.Init();
    assert(fsm.Get_Mode() == CHASSIS_STOP);
}
'''
with tempfile.TemporaryDirectory(prefix="chassis-rotation-fsm-") as directory:
    work = Path(directory)
    (work / "main.h").write_text(
        '#pragma once\n#include <cstdint>\nuint32_t HAL_GetTick();\n', encoding="utf-8")
    cpp, exe = work / "test.cpp", work / "test.exe"
    cpp.write_text(harness, encoding="utf-8")
    subprocess.run([*CXX, "-std=c++17", "-I", work.as_posix(), "-I", ROOT.as_posix(),
                    "-I", (ROOT / "user/core").as_posix(), cpp.as_posix(),
                    (ROOT / "fsm/chassis_fsm.cpp").as_posix(),
                    (ROOT / "fsm/transfer_image_fsm.cpp").as_posix(),
                    (ROOT / "user/core/Alg/FSM/alg_fsm.cpp").as_posix(),
                    (ROOT / "user/core/Alg/PID/pid.cpp").as_posix(),
                    "-o", exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: RMB routes ordinary mouse turning to Yaw, release restores turning; Ctrl/B, nine switches, STOP and gyro spin")
