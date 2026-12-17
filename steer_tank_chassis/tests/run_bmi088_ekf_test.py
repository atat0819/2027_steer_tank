"""Compile and exercise the real portable quaternion filter without STM32 HAL."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("g++") or r"D:\CodeTools\msys64\usr\bin\g++.exe"
env = os.environ.copy()
env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
sources = [
    "tests/bmi088_ekf_test.cpp",
    "tests/stubs/bmi088_io_stub.cpp",
    "user/core/BSP/BMI088/bsp_bmi088.cpp",
    "user/core/Alg/Basic/alg_basic.cpp",
    "user/core/Alg/Matrix/alg_matrix.cpp",
    "user/core/Alg/PID/alg_pid.cpp",
    "user/core/Alg/Quaternion/alg_quaternion.cpp",
    "user/core/Alg/Filter/EKF/alg_filter_ekf.cpp",
]
with tempfile.TemporaryDirectory(prefix="bmi088_ekf_") as temp:
    binary = Path(temp) / "bmi088_ekf_test.exe"
    command = [compiler, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter",
               "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
               "-DBMI088_USE_BOARD_GYRO_CALIBRATION=0", # Analytic cases supply already calibrated SI measurements.
               "-Itests/stubs", "-Iuser/core", *sources, "-o", str(binary)]
    subprocess.run(command, cwd=root, env=env, check=True)
    subprocess.run([str(binary)], cwd=root, env=env, check=True)
    # Exercise the firmware default with the recorded board bias and a real biased rotation.
    calibration_command = [arg for arg in command if arg != "-DBMI088_USE_BOARD_GYRO_CALIBRATION=0"]
    calibration_command[calibration_command.index("tests/bmi088_ekf_test.cpp")] = "tests/bmi088_calibration_test.cpp"
    subprocess.run(calibration_command, cwd=root, env=env, check=True)
    subprocess.run([str(binary)], cwd=root, env=env, check=True)
    print("PASS board gyro calibration, neutral accel, stationary and rotation integration")
