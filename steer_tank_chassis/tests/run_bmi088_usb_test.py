"""Compile the actual C snapshot sender; reuse the existing USB framing regression."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
assert (root / 'RtosTask/bmi088_usb.c').exists(), 'BMI088 USB sender is not implemented'
compiler = shutil.which('gcc') or r'D:\CodeTools\msys64\usr\bin\gcc.exe'
environment = os.environ.copy()
environment['PATH'] = str(Path(compiler).parent) + os.pathsep + environment.get('PATH', '')
build_root = root / 'tests/build'
build_root.mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(prefix='bmi088_usb_', dir=build_root) as temporary:
    directory = Path(temporary)
    # can_send_task.hpp only needs the CMSIS declaration include when compiled as C.
    (directory / 'cmsis_os.h').write_text('#pragma once\n', encoding='utf-8')
    executable = directory / 'usb.exe'
    subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-I' + directory.as_posix(), '-Iuser/core', 'tests/bmi088_usb_test.c',
                    'RtosTask/bmi088_usb.c', '-lm', '-o', executable.as_posix()],
                   cwd=root, env=environment, check=True)
    subprocess.run([str(executable)], cwd=root, env=environment, check=True)
print('PASS BMI088 USB: 34 channels, HI12 Euler + Gyro Z, existing units and calibration channels', flush=True)
subprocess.run([sys.executable, 'tests/vofa_send_test.py'], cwd=root, env=environment, check=True)
subprocess.run([sys.executable, 'tests/bmi088_usb_command_test.py'], cwd=root, env=environment, check=True)
