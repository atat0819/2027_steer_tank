"""Compile the allocator against the firmware's actual fitted power coefficients."""
from pathlib import Path
import re
import subprocess
import tempfile
from run_swerve_tests import CXX

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
coefficients = re.search(r"float poly_coeffs\[6\] = \{.*?\};", source, re.S).group(0)
config = (ROOT / "fsm/chassis_fsm.hpp").read_text(encoding="utf-8")
turn_config = "\n".join(re.findall(
    r"constexpr float (?:KEYBOARD_SPEED_RAMP_STEP|MOUSE_TURN_WHEEL_SPEED_M_S|MOUSE_TURN_PRIORITY_A|YAW_PRIORITY_A|"
    r"drive_direction\[4\]|MAX_WZ_RAD_S|CHASSIS_MAX_VX_M_S|MAX_VY_M_S)\s*=[^;]+;", config))
assert "chassis_power_allocator.Allocate(" in source
assert "stair_retract_power_split" not in source
assert "if (CHASSIS_POWER_LIMIT_ENABLED)" in source
assert "chassis_power_ctrl.DecayingCurrent(" not in source
assert "TURN_MAX_ACCEL_ERROR_M_S" not in source
with tempfile.TemporaryDirectory(prefix="chassis-allocation-") as directory:
    work = Path(directory)
    (work / "task_power_coefficients.hpp").write_text(coefficients + "\n" + turn_config, encoding="utf-8")
    executable = work / "test.exe"
    subprocess.run([*CXX, "-std=c++17", "-Wall", "-Wextra", "-I", str(ROOT),
                    "-I", str(work), str(ROOT / "tests/chassis_power_allocator_test.cpp"),
                    "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
