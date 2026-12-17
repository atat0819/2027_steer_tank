"""Extract and compile BMI088_USB_Send from imu_task.cpp as C11; reuse USB framing regression."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
imu_source = (root / 'RtosTask/imu_task.cpp').read_text(encoding='utf-8')
match = re.search(r'void BMI088_USB_Send\(void\)\s*\{', imu_source)
assert match, 'BMI088_USB_Send is not implemented in RtosTask/imu_task.cpp'
depth, end = 1, match.end()
while depth:
    depth += (imu_source[end] == '{') - (imu_source[end] == '}')
    end += 1
usb_send_fn = imu_source[match.start():end]

compiler = shutil.which('gcc') or r'D:\CodeTools\msys64\usr\bin\gcc.exe'
environment = os.environ.copy()
environment['PATH'] = str(Path(compiler).parent) + os.pathsep + environment.get('PATH', '')
build_root = root / 'tests/build'
build_root.mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(prefix='bmi088_usb_', dir=build_root) as temporary:
    directory = Path(temporary)
    usb_c = directory / 'bmi088_usb_extracted.c'
    usb_c.write_text('#include "imu_task.hpp"\nvoid vofa_sendN(const float *data, uint8_t count);\n' + usb_send_fn + '\n',
                     encoding='utf-8')
    executable = directory / 'usb.exe'
    subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-IRtosTask', '-Iuser/core', 'tests/bmi088_usb_test.c',
                    usb_c.as_posix(), '-lm', '-o', executable.as_posix()],
                   cwd=root, env=environment, check=True)
    subprocess.run([str(executable)], cwd=root, env=environment, check=True)
print('PASS BMI088 USB: 34 channels, HI12 Euler + Gyro Z, existing units and calibration channels', flush=True)
subprocess.run([sys.executable, 'tests/vofa_send_test.py'], cwd=root, env=environment, check=True)
subprocess.run([sys.executable, 'tests/bmi088_usb_command_test.py'], cwd=root, env=environment, check=True)
