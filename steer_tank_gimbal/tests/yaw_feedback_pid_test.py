"""Compile actual encoder PID calls and the remote/keymouse outer-loop selection."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class EncoderPidTest(unittest.TestCase):
    def test_encoder_pid_calls_and_resets(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
        self.assertEqual(task.count("ResetPitchAnglePids();"), 3)
        for source in ("remote", "keymouse"):
            for feedback in ("encoder", "hi12"):
                name = f"pitch_{source}_angle_{feedback}_pid"
                self.assertIn(f"ALG::PID::PID {name}(", task)
                self.assertIn(f"{name}.reset();", task)

    def test_independent_pitch_gains(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
        begin = task.index("auto &pitch_angle_pid =")
        expression = task[begin:task.index("pitch_mit_kd =", begin)]
        begin = task.index("static void ResetPitchAnglePids()")
        reset = task[begin:task.index("\n}", begin)+2]
        harness = r'''
#include <cassert>
#include "user/core/Alg/PID/pid.hpp"
ALG::PID::PID pitch_remote_angle_encoder_pid(7,0,0,100,10,10);
ALG::PID::PID pitch_keymouse_angle_encoder_pid(13,0,0,100,10,10);
ALG::PID::PID pitch_remote_angle_hi12_pid(17,0,0,100,10,10);
ALG::PID::PID pitch_keymouse_angle_hi12_pid(23,0,0,100,10,10);
RESET
float select(bool is_keymouse, bool pitch_using_encoder) {
    float pitch_error=1,pitch_target_speed=0;
    EXPRESSION
    return pitch_target_speed;
}
int main() {
    assert(select(false,true)==7);
    assert(pitch_keymouse_angle_encoder_pid.getOutput()==0);
    assert(select(true,true)==13);
    assert(select(false,false)==17);
    assert(select(true,false)==23);
    pitch_remote_angle_encoder_pid.setK(9,0,0);
    assert(select(false,true)==9);
    assert(select(false,false)==17);
    ResetPitchAnglePids();
    assert(pitch_remote_angle_encoder_pid.getOutput()==0);
    assert(pitch_remote_angle_hi12_pid.getOutput()==0);
    assert(pitch_keymouse_angle_encoder_pid.getOutput()==0);
    assert(pitch_keymouse_angle_hi12_pid.getOutput()==0);
    assert(select(true,true)==13);
}
'''.replace("EXPRESSION", expression).replace("RESET", reset)
        self.compile_and_run(harness)

    def compile_and_run(self, harness):
        with tempfile.TemporaryDirectory(prefix="yaw_pid_") as temp:
            cpp = Path(temp) / "test.cpp"
            exe = Path(temp) / "test.exe"
            cpp.write_text(harness, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-I", ROOT.as_posix(),
                            "-I", (ROOT / "user/core/Alg/PID").as_posix(), cpp.as_posix(),
                            (ROOT / "user/core/Alg/PID/pid.cpp").as_posix(), "-o", exe.as_posix()], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
