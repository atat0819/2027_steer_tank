"""Run the chassis steering ramp with the production slope planner."""
from pathlib import Path
import re
import subprocess
import tempfile
from run_swerve_tests import CXX

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
config = (root / "fsm/chassis_fsm.hpp").read_text(encoding="utf-8")
reset = "steer_speed_ramp[i].TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);"
assert source.count("steer_speed_target[i] = 0.0f;") == 2
assert len(re.findall(r"steer_speed_target\[i\] = 0\.0f;\s*" + re.escape(reset), source)) == 2
step = re.search(r"constexpr float STEER_SPEED_RAMP_STEP = .*?;", config)[0]
ramps = re.search(r"Alg::Utility::SlopePlanning steer_speed_ramp\[4\].*?;", source, re.S)[0]
begin = source.index("steer_angle_pid[i].UpDate(angle_error, 0.0f);")
split = source.index("steer_speed_target[i] = speed_target;", begin) + len("steer_speed_target[i] = speed_target;")
body = source[source.index(";", begin)+1:split]
voltage = source[split:source.index("const float voltage_raw", split)]
assert "steer_speed_pid[i].UpDate(speed_target, steer_speed[i])" in source
gains = "\n".join(re.findall(r"constexpr float (?:DEG_TO_RAD|STEER_\w*KP\w*|STEER_FF_\w+) = .*?;", config))
pids = re.search(r"ALG::PID::PID steer_angle_pid\[4\].*?steer_speed_pid\[4\].*?;", source, re.S)[0]
schedule = source[source.index("const float angle_error = steer_target[i]"):source.rindex("const float requested_speed", 0, begin)]
host = f"""
#include <cassert>
#include <algorithm>
#include <cmath>
#include "user/core/Alg/PID/pid.hpp"
{gains}
{pids}
void check_gain(int i, float degrees, float expected_angle_kp, float expected_speed_kp) {{
    float steer_target[4] = {{}}, steer_angle[4] = {{}};
    steer_target[i] = degrees * DEG_TO_RAD;
    {schedule}
    assert(fabsf(steer_angle_pid[i].getKp() - expected_angle_kp) < 1e-5f);
    assert(fabsf(steer_speed_pid[i].getKp() - expected_speed_kp) < 1e-5f);
}}
#include "user/core/Alg/UtilityFunction/SlopePlanning.hpp"
{step}
{ramps}
float steer_speed_target[4];
float run(int i, float requested_speed) {{
    {body}
    assert(speed_target == steer_speed_target[i]);
    return speed_target;
}}
void check_voltage(float degrees, float speed_target, float feedback, float expected) {{
    int i = 0;
    float steer_target[4] = {{}}, steer_angle[4] = {{}};
    steer_target[i] = degrees * DEG_TO_RAD;
    {schedule}
    float steer_speed[4] = {{feedback}};
    {voltage}
    assert(fabsf(voltage_v - expected) < 1e-5f);
}}
int main() {{
    check_voltage(0, 0, 0, 0);
    check_voltage(5, 1, 1, 0);
    check_voltage(-10, -2, -2, 0);
    check_voltage(15, 4, 4, 0.3f);
    check_voltage(-20, -6, -6, -0.9f);
    check_voltage(90, 1, 1, 0.15f);
    check_voltage(90, 12, 12, 1.8f);
    check_voltage(90, 12, 2, 24);
    check_voltage(-90, -12, -2, -24);
    check_gain(0, 0, 16, 1.7f);
    check_gain(1, 5, 20, 2.05f);
    check_gain(2, -5, 20, 2.05f);
    check_gain(3, 10, 24, 2.4f);
    check_gain(3, 15, 25, 2.45f);
    check_gain(3, -20, 26, 2.5f);
    check_gain(3, -90, 26, 2.5f);
    assert(steer_angle_pid[0].getKp() == 16 && steer_speed_pid[0].getKp() == 1.7f);
    check_gain(3, 0, 16, 1.7f);
    for (int k=1; k<=12; ++k) {{
        assert(run(0,12) == k);
        assert(run(1,-12) == -k);
    }}
    assert(run(0,2)==2 && run(1,-1)==-1);
    assert(run(0,-8)==-1.0f && run(1,8)==1.0f);
    assert(run(2,0.2f)==0.2f && run(3,-0.3f)==-0.3f);
    assert(run(1,0)==0);
    int i=0;
    {reset}
    assert(run(0,-10)==-1.0f);
}}
"""
with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp)/"ramp.cpp"
    exe = cpp.with_suffix(".exe")
    cpp.write_text(host, encoding="utf-8")
    subprocess.run([*CXX, "-std=c++17", "-I", root.as_posix(), cpp.as_posix(),
                    (root/"user/core/Alg/PID/pid.cpp").as_posix(),
                    (root/"user/core/Alg/UtilityFunction/SlopPlanning.cpp").as_posix(), "-o", exe.as_posix()], check=True)
    subprocess.run([exe.as_posix()], check=True)
print("PASS: steering feedforward, voltage limits, gains, acceleration, braking, reversal, independent wheels and reset")
