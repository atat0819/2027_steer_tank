"""Pitch encoder snapshot and fallback with HI12 enabled."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class EncoderOnlyTest(unittest.TestCase):
    def test_encoder_fallback_blocks_vision(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
        self.assertIn("pitch_vision_valid = !pitch_using_encoder && pitch_vision_snapshot.valid", task)
        self.assertIn("pitch_input.vision_ready = pitch_vision_valid;", task)
        self.assertIn("UpdateMotorEnable(pitch_motor, pitch_recovery_fsm, pitch_motor_online", task)
        self.assertIn("pitch_gimbal_fsm.Limit_Torque(pitch_control_output)", task)

    def test_motor_snapshot_preserves_selected_feedback(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
        begin = task.rindex("static void UpdatePitchMotorFeedback()")
        selector = task[begin:task.index("\n}", begin) + 2]
        code = r'''
#include <cassert>
#include <cstdint>
struct {
    float angle=0.4f,speed=-0.6f;
    float getAngleDeg(int slot) { assert(slot==1); return 30.0f; }
    float getAngleRad(int slot) { assert(slot==1); return angle; }
    float getVelocityRpm(int slot) { assert(slot==1); return 6.0f; }
    float getVelocityRads(int slot) { assert(slot==1); return speed; }
    float getCurrent(int slot) { assert(slot==1); return 1.0f; }
    float getTorque(int slot) { assert(slot==1); return 2.0f; }
    uint8_t getTemperature(int slot) { assert(slot==1); return 25; }
    float getAddAngleDeg(int slot) { assert(slot==1); return 390.0f; }
} pitch_motor;
struct {
    float angle_deg,angle_rad,velocity_rpm,velocity_rads,current_a,torque_nm,delta_angle;
    uint8_t temperature;
} dm4340_state[2];
float pitch_current_angle=0,pitch_current_speed=0;
SELECTOR
int main() {
    UpdatePitchMotorFeedback();
    assert(dm4340_state[1].angle_rad==0.4f && dm4340_state[1].velocity_rads==-0.6f);
    assert(pitch_current_angle==0 && pitch_current_speed==0);
    assert(dm4340_state[0].angle_rad==0 && dm4340_state[1].torque_nm==2.0f);
    pitch_motor.angle=0.8f; pitch_motor.speed=1.2f;
    UpdatePitchMotorFeedback();
    assert(dm4340_state[1].angle_rad==0.8f && dm4340_state[1].velocity_rads==1.2f);
    assert(pitch_current_angle==0 && pitch_current_speed==0);
}
'''.replace("SELECTOR", selector)
        with tempfile.TemporaryDirectory(prefix="pitch_encoder_") as directory:
            cpp = Path(directory) / "test.cpp"
            exe = Path(directory) / "test.exe"
            cpp.write_text(code, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            str(cpp), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
