"""Run production gantry FSM tests for coarse angle synchronization."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory() as directory:
    exe = Path(directory) / "gantry_sync_test.exe"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
        (ROOT / "tests/gantry_manual_test.cpp").as_posix(),
        (ROOT / "fsm/gantry_fsm.cpp").as_posix(), "-o", exe.as_posix(),
    ], check=True)
    subprocess.run([str(exe)], check=True)

print("PASS: gantry synchronization directions, independent gains/references, deadband, limits and stop gates")
