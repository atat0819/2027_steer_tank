"""Verify Pitch HI12 IMU dual-loop feedback, gravity calibration and encoder fallback."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class FeedbackIntegrationTest(unittest.TestCase):
    def test_gravity_imu_and_encoder_horizontal_zero(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8-sig")
        self.assertTrue("PITCH_ENCODER_HORIZONTAL_RAD = -70.37f * DEG_TO_RAD" in task,
                        "temporary horizontal encoder zero is missing")
        start = task.index(" // 重力补偿按当前生效参考系计算水平角：")
        end = task.index(" float pitch_mit_kd", start)
        block = task[start:end]
        header = (ROOT / "user/core/Alg/Feedforward/Feedforward.hpp").read_text(encoding="utf-8-sig")
        start = header.index("    class Gravity\n")
        end = header.index("\n    };", start) + len("\n    };")
        harness = '#include <cassert>\n#include <cmath>\n#include "feeder_fsm/pitch_load_table.hpp"\nnamespace Alg::Feedforward {\n'
        harness += header[start:end] + '\n}\n'
        harness += 'constexpr float DEG_TO_RAD=3.14159265358979323846f/180.0f;\n'
        harness += 'constexpr float PITCH_ENCODER_HORIZONTAL_RAD=-70.37f*DEG_TO_RAD;\n'
        harness += 'struct { float angle_rad = 0.0f; } dm4340_state[2];\n'
        harness += 'Alg::Feedforward::Gravity pitch_gravity_ff(2.0f,0.0f);\n'
        harness += 'volatile float g_pitch_static_load_ff_scale = 0.0f;\n'
        harness += 'float compute(bool pitch_using_encoder, float enc_angle, float pitch_current_angle){\n'
        harness += 'dm4340_state[1].angle_rad = enc_angle;\n'
        harness += block + 'return pitch_gravity_output;\n}\n'
        harness += r'''
int main() {
    assert(compute(true, PITCH_ENCODER_HORIZONTAL_RAD, PITCH_ENCODER_HORIZONTAL_RAD)==2.0f);
    assert(compute(false, 0.2f, 0.0f)==2.0f);
    for (float angle : {-10.0f, 20.0f}) {
        const float actual_enc=compute(true, PITCH_ENCODER_HORIZONTAL_RAD+angle*DEG_TO_RAD, PITCH_ENCODER_HORIZONTAL_RAD+angle*DEG_TO_RAD);
        const float actual_imu=compute(false, 0.2f, angle*DEG_TO_RAD);
        assert(std::fabs(actual_enc-2.0f*std::cos(angle*DEG_TO_RAD))<0.00001f);
        assert(std::fabs(actual_imu-2.0f*std::cos(angle*DEG_TO_RAD))<0.00001f);
    }
    g_pitch_static_load_ff_scale = 1.0f;
    const float imu_13 = -13.0f * DEG_TO_RAD;
    const float expected_imu_13 = 2.0f * std::cos(imu_13) + PitchStaticLoadTable::Evaluate(imu_13);
    assert(std::fabs(compute(false, -73.7f * DEG_TO_RAD, imu_13) - expected_imu_13) < 0.00001f);
    const float enc_80 = -80.0f * DEG_TO_RAD;
    const float expected_80 = 2.0f * std::cos(enc_80 - PITCH_ENCODER_HORIZONTAL_RAD)
                              + PitchStaticLoadTable::EvaluateFromEncoderFallback(enc_80);
    assert(std::fabs(compute(true, enc_80, enc_80) - expected_80) < 0.00001f);
}
'''
        harness = '#include <initializer_list>\n' + harness
        with tempfile.TemporaryDirectory(prefix="pitch_zero_") as temp:
            cpp = Path(temp) / "test.cpp"
            exe = Path(temp) / "test.exe"
            cpp.write_text(harness, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-I", ROOT.as_posix(),
                            cpp.as_posix(), "-o", exe.as_posix()], check=True)
            subprocess.run([str(exe)], check=True)

    def test_imu_source_switching_reanchor_and_raw_encoder_limits(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8-sig")
        self.assertIn("pitch_imu_feedback_fsm.Update(pitch_imu_online, pitch_imu_sample, HAL_GetTick())", task)
        self.assertIn("pitch_gimbal_fsm.Update_Angle_Limit(dm4340_state[1].angle_rad, pitch_current_angle)", task)
        self.assertLess(task.index("pitch_target_angle = pitch_current_angle;"),
                        task.index("UpdateMotorEnable(pitch_motor,"))
        loop = task.split("    for(;;)", 1)[1]
        self.assertLess(loop.index("UpdatePitchMotorFeedback();"),
                        loop.index("if (!remote_enabled ||"))

        begin = loop.index("        const uint32_t pitch_imu_tick")
        stop = loop.index("        const bool double_down")
        self.assertLess(loop.index("UpdatePitchMotorFeedback();"), begin)
        self.assertLess(loop.index("pitch_current_angle = pitch_using_encoder"), stop)
        self.assertLess(loop.index("pitch_current_speed = pitch_using_encoder"), stop)
        selector = loop[begin:stop]
        reanchor_begin = task.index("  if (pitch_motor_ready && pitch_feedback_source_changed)")
        reanchor = task[reanchor_begin:task.index("\n  }", reanchor_begin) + len("\n  }")]

        sign = next(line for line in task.splitlines() if line.startswith("constexpr float PITCH_IMU_SIGN"))
        self.assertNotIn("PITCH_IMU_SIGN * pitch_vision_snapshot", task)
        harness = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include "feeder_fsm/imu_feedback_fsm.hpp"

SIGN_DECL
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
float DegreesToRadians(float v) { return v * 0.01745329252f; }
bool g_imu_online = true;

uint32_t g_tick = 0;
uint32_t HAL_GetTick() { return g_tick; }

struct {
    unsigned GetFrameCount() { return 1; }
    unsigned GetLastFrameMs() { return g_imu_online ? g_tick : g_tick-100U; }
    float GetAngle(int i) { assert(i==1); return 10; }
    float GetGyro(int i) { assert(i==0); return -20; }
} imu;
ImuFeedbackFSM pitch_imu_feedback_fsm;
struct { float angle_rad = 0.8f; float velocity_rads = 0.2f; } dm4340_state[2];
float pitch_current_angle = 0.0f, pitch_current_speed = 0.0f;
bool pitch_using_encoder = true;
bool pitch_motor_ready = true;
int reanchors = 0, resets = 0, mouse_delta_y = 5;
struct {
    float target = 0.0f;
    void ReAnchor(float a) { ++reanchors; target = a; }
} pitch_gimbal_fsm;
void ResetPitchControlState() { ++resets; }

void step() {
SELECTOR
    assert(pitch_imu_sample.pitch_speed_rad_s == DegreesToRadians(-20));
REANCHOR
}

int main() {
    g_tick = 0;
    step();
    assert(pitch_using_encoder && pitch_current_angle == 0.8f && reanchors == 0);

    g_tick = 99;
    step();
    assert(pitch_using_encoder && reanchors == 0);

    g_tick = 100;
    step();
    assert(!pitch_using_encoder && pitch_current_angle == DegreesToRadians(10) && pitch_current_speed == DegreesToRadians(-20));
    assert(reanchors == 1 && resets == 1 && mouse_delta_y == 0 && pitch_gimbal_fsm.target == DegreesToRadians(10));

    // Fault falls back to encoder immediately and re-anchors to encoder angle.
    g_imu_online = false;
    g_tick = 105;
    step();
    assert(pitch_using_encoder && pitch_current_angle == 0.8f && pitch_current_speed == 0.2f);
    assert(reanchors == 2 && resets == 2 && pitch_gimbal_fsm.target == 0.8f);

    // Recovery requires another 100 ms continuous health.
    g_imu_online = true;
    g_tick = 150; step(); assert(pitch_using_encoder && reanchors == 2);
    g_tick = 249; step(); assert(pitch_using_encoder && reanchors == 2);
    g_tick = 250; step(); assert(!pitch_using_encoder && reanchors == 3 && resets == 3);
}
'''.replace("SIGN_DECL", sign).replace("SELECTOR", selector).replace("REANCHOR", reanchor)
        with tempfile.TemporaryDirectory(prefix="imu_fb_int_") as temp:
            cpp = Path(temp) / "test.cpp"
            exe = Path(temp) / "test.exe"
            cpp.write_text(harness, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT), cpp.as_posix(), "-o", exe.as_posix()], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
