"""Portable swerve regression suite. Set ZIG to a zig executable, or use g++ on PATH."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def compiler():
    if os.environ.get("ZIG"):
        return [os.environ["ZIG"], "c++"]
    if os.environ.get("CXX"):
        return [os.environ["CXX"]]
    for name in ("g++", "clang++", "zig"):
        if shutil.which(name):
            return [name, "c++"] if name == "zig" else [name]
    raise SystemExit("Set CXX to a host C++17 compiler or ZIG to a zig executable.")


CXX = compiler()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--svd", action="store_true", help="also check the solver against NumPy SVD")
    args = parser.parse_args()
    print("Host compiler:", *CXX, flush=True)
    scripts = ["swerve_integration", "omni_swerve_calculation", "chassis_power_allocator",
               "swerve_drive_task", "chassis_force_vofa", "chassis_rotation_fsm", "steer_speed_ramp"]
    if args.svd:
        scripts.append("swerve_svd")
    for name in scripts:
        subprocess.run([sys.executable, "-B", f"tests/{name}_test.py"], cwd=ROOT, check=True)
    with tempfile.TemporaryDirectory(prefix="swerve-") as tmp:
        for name, units in (("swerve_force_control", []),
                            ("chassis_keyboard_fsm", ["fsm/chassis_keyboard_fsm.cpp"])):
            exe = Path(tmp) / (name + ".exe")
            subprocess.run([*CXX, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I.", "-Iuser",
                            f"tests/{name}_test.cpp", *units, "-o", str(exe)], cwd=ROOT, check=True)
            subprocess.run([str(exe)], cwd=ROOT, check=True)
            print("PASS:", name, flush=True)
    print(f"PASS: {len(scripts) + 2} swerve suites")


if __name__ == "__main__":
    main()
