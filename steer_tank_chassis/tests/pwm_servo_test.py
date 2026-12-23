"""Compile and exercise the PWM servo driver against a HAL TIM stub."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
header = root / "user/core/BSP/Servo_PWM/PwmServo.hpp"
source = header.with_suffix(".cpp")
assert header.is_file(), "Missing PwmServo.hpp"
assert source.is_file(), "Missing PwmServo.cpp"

project_path = root / "MDK-ARM/tank_chassis.uvprojx"
project = ET.parse(project_path).getroot()
for name in ("PwmServo.cpp", "PwmServo.hpp"):
    entries = [f for f in project.iter("File") if f.findtext("FileName") == name]
    assert len(entries) == 1, name
    assert (project_path.parent / entries[0].findtext("FilePath").replace("\\", "/")).is_file()

tim_stub = r'''
#pragma once
#include <cstdint>
#include <vector>

enum HAL_StatusTypeDef { HAL_OK = 0, HAL_ERROR = 1 };
enum : uint32_t {
    TIM_CHANNEL_1 = 0x00U,
    TIM_CHANNEL_2 = 0x04U,
    TIM_CHANNEL_3 = 0x08U,
    TIM_CHANNEL_4 = 0x0CU,
};

struct TIM_HandleTypeDef {
    uint32_t ccr[4] = {0, 0, 0, 0};
    int start_calls = 0;
    int stop_calls = 0;
    HAL_StatusTypeDef next_start_status = HAL_OK;
    HAL_StatusTypeDef next_stop_status = HAL_OK;
    std::vector<uint32_t> ccr_at_start;
};

inline uint32_t &ChannelRef(TIM_HandleTypeDef *htim, uint32_t channel) {
    return htim->ccr[channel >> 2];
}

inline void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value) {
    ChannelRef(htim, channel) = value;
}

inline HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel) {
    ++htim->start_calls;
    htim->ccr_at_start.push_back(ChannelRef(htim, channel));
    return htim->next_start_status;
}

inline HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel) {
    (void)channel;
    ++htim->stop_calls;
    return htim->next_stop_status;
}
'''

checks = r'''
#include <cassert>
#include <cmath>
#include <limits>
#include "user/core/BSP/Servo_PWM/PwmServo.hpp"

using BSP::SERVO::PwmServo;
using BSP::SERVO::PwmServoConfig;

void check_near(float value, float expected) {
    assert(std::fabs(value - expected) < 0.05f);
}

int main() {
    // 1. Default 0..180 deg mapping, clamping, Start(), Release(), Stop().
    TIM_HandleTypeDef tim1;
    PwmServo servo(&tim1, TIM_CHANNEL_3);
    assert(servo.IsConfigValid());
    assert(!servo.IsStarted());
    assert(servo.IsReleased());
    assert(servo.GetTargetPulseUs() == 1500);
    check_near(servo.GetTargetAngleDeg(), 90.0f);

    assert(servo.SetAngle(0.0f));
    assert(tim1.start_calls == 1);
    assert(tim1.ccr_at_start.size() == 1 && tim1.ccr_at_start[0] == 500U);
    assert(tim1.ccr[2] == 500U);
    assert(servo.IsStarted() && !servo.IsReleased());
    assert(servo.GetTargetPulseUs() == 500U);
    check_near(servo.GetTargetAngleDeg(), 0.0f);

    assert(servo.SetAngle(90.0f));
    assert(tim1.start_calls == 1);
    assert(tim1.ccr[2] == 1500U);

    assert(servo.SetAngle(180.0f));
    assert(tim1.ccr[2] == 2500U);

    assert(servo.SetAngle(-10.0f));
    assert(tim1.ccr[2] == 500U);
    check_near(servo.GetTargetAngleDeg(), 0.0f);

    assert(servo.SetAngle(200.0f));
    assert(tim1.ccr[2] == 2500U);
    check_near(servo.GetTargetAngleDeg(), 180.0f);

    // Reject NaN / Inf without disturbing CCR or targets.
    assert(!servo.SetAngle(std::numeric_limits<float>::quiet_NaN()));
    assert(!servo.SetAngle(std::numeric_limits<float>::infinity()));
    assert(!servo.SetAngle(-std::numeric_limits<float>::infinity()));
    assert(tim1.ccr[2] == 2500U);
    check_near(servo.GetTargetAngleDeg(), 180.0f);

    // SetPulseUs clamping and SetCenter.
    assert(servo.SetPulseUs(100));
    assert(tim1.ccr[2] == 500U);
    assert(servo.SetPulseUs(4000));
    assert(tim1.ccr[2] == 2500U);
    assert(servo.SetCenter());
    assert(tim1.ccr[2] == 1500U);
    check_near(servo.GetTargetAngleDeg(), 90.0f);

    // Release clears CCR without calling HAL_TIM_PWM_Stop; SetAngle resumes cleanly.
    assert(servo.Release());
    assert(tim1.ccr[2] == 0U);
    assert(tim1.stop_calls == 0);
    assert(servo.IsStarted());
    assert(servo.IsReleased());

    assert(servo.SetAngle(45.0f));
    assert(tim1.start_calls == 1);
    assert(tim1.ccr[2] == 1000U);
    assert(!servo.IsReleased());

    // Stop clears CCR and calls HAL_TIM_PWM_Stop; Start() resumes at last target.
    assert(servo.Stop());
    assert(tim1.ccr[2] == 0U);
    assert(tim1.stop_calls == 1);
    assert(!servo.IsStarted());
    assert(servo.IsReleased());

    assert(servo.Start());
    assert(tim1.start_calls == 2);
    assert(tim1.ccr_at_start.back() == 1000U);
    assert(servo.IsStarted() && !servo.IsReleased());

    // 2. Start(initial_pulse_us) preloads clamped pulse before HAL_TIM_PWM_Start.
    TIM_HandleTypeDef tim_init;
    PwmServo preloaded(&tim_init, TIM_CHANNEL_1);
    assert(preloaded.Start(2900));
    assert(tim_init.start_calls == 1);
    assert(tim_init.ccr_at_start[0] == 2500U);
    assert(preloaded.GetTargetPulseUs() == 2500U);
    check_near(preloaded.GetTargetAngleDeg(), 180.0f);

    // 3. Custom -90..+90 deg and 0..270 deg with invert_direction.
    TIM_HandleTypeDef tim_sym;
    PwmServoConfig sym_cfg{500, 2500, 20000, -90.0f, 90.0f, false};
    PwmServo sym(&tim_sym, TIM_CHANNEL_1, sym_cfg);
    assert(sym.Start());
    assert(tim_sym.ccr[0] == 1500U);
    check_near(sym.GetTargetAngleDeg(), 0.0f);
    assert(sym.SetAngle(-90.0f) && tim_sym.ccr[0] == 500U);
    assert(sym.SetAngle(90.0f) && tim_sym.ccr[0] == 2500U);

    TIM_HandleTypeDef tim_inv;
    PwmServoConfig inv_cfg{500, 2500, 20000, 0.0f, 270.0f, true};
    PwmServo inv(&tim_inv, TIM_CHANNEL_3, inv_cfg);
    assert(inv.SetAngle(0.0f) && tim_inv.ccr[2] == 2500U);
    assert(inv.SetAngle(135.0f) && tim_inv.ccr[2] == 1500U);
    assert(inv.SetAngle(270.0f) && tim_inv.ccr[2] == 500U);
    assert(inv.SetPulseUs(2500));
    check_near(inv.GetTargetAngleDeg(), 0.0f);

    // 4. Invalid configurations & HAL_ERROR paths.
    PwmServo null_tim(nullptr, TIM_CHANNEL_3);
    assert(!null_tim.IsConfigValid());
    assert(!null_tim.Start() && !null_tim.SetAngle(90.0f) && !null_tim.Release() && !null_tim.Stop());

    TIM_HandleTypeDef tim_err;
    PwmServo bad_pulse(&tim_err, TIM_CHANNEL_3, PwmServoConfig{2500, 500, 20000, 0.0f, 180.0f, false});
    assert(!bad_pulse.IsConfigValid() && !bad_pulse.Start());

    PwmServo bad_period(&tim_err, TIM_CHANNEL_3, PwmServoConfig{500, 20000, 20000, 0.0f, 180.0f, false});
    assert(!bad_period.IsConfigValid() && !bad_period.SetPulseUs(1000));

    PwmServo bad_angle(&tim_err, TIM_CHANNEL_3, PwmServoConfig{500, 2500, 20000, 180.0f, 180.0f, false});
    assert(!bad_angle.IsConfigValid() && !bad_angle.SetAngle(90.0f));

    tim_err.next_start_status = HAL_ERROR;
    PwmServo hal_fail(&tim_err, TIM_CHANNEL_3);
    assert(!hal_fail.SetAngle(45.0f));
    assert(!hal_fail.IsStarted());
    assert(hal_fail.IsReleased());
    assert(hal_fail.GetTargetPulseUs() == 1500U);
    tim_err.next_start_status = HAL_OK;
    assert(hal_fail.SetAngle(45.0f));
    assert(hal_fail.IsStarted() && hal_fail.GetTargetPulseUs() == 1000U);
}
'''

with tempfile.TemporaryDirectory(prefix="pwm_servo_") as directory:
    work = Path(directory)
    servo_dir = work / "user/core/BSP/Servo_PWM"
    servo_dir.mkdir(parents=True)
    shutil.copy2(header, servo_dir / header.name)
    shutil.copy2(source, servo_dir / source.name)
    (work / "tim.h").write_text(tim_stub, encoding="utf-8")
    (work / "test.cpp").write_text(checks, encoding="utf-8")
    subprocess.run(
        [
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
            "-I", ".", "test.cpp", "user/core/BSP/Servo_PWM/PwmServo.cpp",
            "-o", "test.exe",
        ],
        cwd=work,
        check=True,
    )
    subprocess.run([str(work / "test.exe")], check=True)

print("PWM servo mapping, clamping, preload start, release, stop and Keil registration passed")
