"""Run portable filter, real register driver and IRQ/queue transport regressions."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which('g++') or r'D:\CodeTools\msys64\usr\bin\g++.exe'
environment = os.environ.copy()
environment['PATH'] = str(Path(compiler).parent) + os.pathsep + environment.get('PATH', '')
subprocess.run([sys.executable, 'tests/run_bmi088_ekf_test.py'], cwd=root, env=environment, check=True)
build_root = root / 'tests/build'
build_root.mkdir(exist_ok=True)
common = ['user/core/Alg/Basic/alg_basic.cpp', 'user/core/Alg/Matrix/alg_matrix.cpp',
          'user/core/Alg/PID/alg_pid.cpp', 'user/core/Alg/Quaternion/alg_quaternion.cpp',
          'user/core/Alg/Filter/EKF/alg_filter_ekf.cpp', 'user/core/BSP/BMI088/bsp_bmi088.cpp']
groups = {
    'static_calibration': ['tests/bmi088_static_calibration_test.cpp', 'tests/stubs/bmi088_io_stub.cpp', *common],
    'voltage': ['tests/bmi088_voltage_test.cpp'],
    'driver': ['tests/bmi088_driver_test.cpp', *common],
    'platform': ['tests/bmi088_platform_test.cpp', *common],
}
with tempfile.TemporaryDirectory(prefix='bmi088_all_', dir=build_root) as temporary:
    for name, sources in groups.items():
        executable = Path(temporary) / (name + '.exe')
        command = [compiler, '-std=c++17', '-O2', '-ffunction-sections', '-fdata-sections',
                   '-Wl,--gc-sections', '-Itests/stubs', '-Iuser/core', '-IRtosTask']
        if name in ('platform', 'voltage'):
            command.insert(6, '-Itests/stubs/bmi088_platform')
        command += [*sources, '-o', str(executable)]
        subprocess.run(command, cwd=root, env=environment, check=True)
        subprocess.run([str(executable)], cwd=root, env=environment, check=True)
        print('PASS BMI088 ' + name + ' regressions', flush=True)
    c_compiler = shutil.which('gcc') or str(Path(compiler).with_name('gcc.exe'))
    for lang_label, lang_compiler, std_flag in (
        ('C11', c_compiler, '-std=c11'),
        ('C++17', compiler, '-std=c++17'),
    ):
        executable = Path(temporary) / (f'interface_{lang_label}.exe'.replace('+', 'p'))
        cmd = [lang_compiler, std_flag, '-Wall', '-Wextra', '-Werror',
               '-IRtosTask', '-Iuser/core', 'tests/bmi088_interface_test.c', '-lm', '-o', str(executable)]
        subprocess.run(cmd, cwd=root, env=environment, check=True)
        subprocess.run([str(executable)], cwd=root, env=environment, check=True)
        print(f'PASS BMI088 interface ({lang_label}) regressions', flush=True)
print('All BMI088 host regressions passed.')
