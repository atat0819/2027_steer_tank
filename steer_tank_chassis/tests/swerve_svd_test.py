"""Optional double-precision SVD reference, independent of the embedded Jacobi solver."""
from pathlib import Path
import subprocess
import tempfile

import numpy as np

from run_swerve_tests import CXX, ROOT

host = r'''
#include "user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
#include <cstdio>
int main(int argc, char** argv) {
    if (argc!=3) return 1;
    auto input=std::fopen(argv[1],"rb");
    auto output=std::fopen(argv[2],"wb");
    if (!input || !output) return 2;
    Alg::CalculationBase::SwerveForceControl ctrl;
    float v[11], out[7];
    while (std::fread(v,sizeof(float),11,input)==11) {
        ctrl.ForwardKinematics(v+4,v,out);
        ctrl.AllocateTorque(v+8,v,out+3);
        if (std::fwrite(out,sizeof(float),7,output)!=7) return 3;
    }
    std::fclose(input);
    std::fclose(output);
}
'''
rng = np.random.default_rng(23456286)
n = 12000
radius = np.sqrt(2.) * .173
az = np.pi * np.array([1, -1, -3, 3]) / 4
delta = np.geomspace(1.e-8, .75, n)[:, None] * rng.normal(size=(n, 4))
angles = np.concatenate([rng.uniform(-7, 7, (n, 4)), az + delta, rng.uniform(-3, 3, (n, 1)) + delta,
                         rng.uniform(-.1, .1, (n, 4)) + [0, np.pi, 0, np.pi],
                         np.linspace(0, 1, n)[:, None] * np.array([1, -1, 1, -1])])
n = len(angles)
data = np.hstack((angles, rng.uniform(-70, 70, (n, 4)),
                  rng.uniform(-1, 1, (n, 3)) * [120, 120, 12])).astype(np.float32)
with tempfile.TemporaryDirectory(prefix="swerve-svd-") as tmp:
    path = Path(tmp)
    source, exe = path / "reference.cpp", path / "reference.exe"
    source.write_text(host, encoding="utf-8")
    subprocess.run([*CXX, "-std=c++17", "-I.", "-Iuser", str(source), "-o", str(exe)], cwd=ROOT, check=True)
    data.tofile(path / "ref.dat")
    subprocess.run([str(exe), str(path / "ref.dat"), str(path / "result.dat")], check=True)
    result = np.fromfile(path / "result.dat", dtype=np.float32).reshape((n, 7))

# The test chassis is square and centered, hence N = 4I for the no-slip reference.
x = data.astype(float)
J = np.stack((np.cos(x[:, :4]), np.sin(x[:, :4]), np.sin(x[:, :4] - az)), axis=2)
U, s, Vh = np.linalg.svd(J, full_matrices=False)
h = np.maximum(4, s[:, :1]**2) * .08
gain = s / (s*s + h*np.maximum(0., 1-s*s/h)**2)
damped = Vh.transpose(0, 2, 1) @ (gain[:, :, None] * U.transpose(0, 2, 1))
speed = x[:, 4:8, None] * .045
v0 = J.transpose(0, 2, 1) @ speed / 4
ref = (v0 + damped @ (speed - J @ v0)).squeeze(-1) / [1., 1., radius]
torque = (damped.transpose(0, 2, 1) @ (x[:, 8:] / [1., 1., radius])[:, :, None]).squeeze(-1) * .045
diff = np.abs(result - np.hstack([ref, torque]))
assert np.isfinite(result).all()
assert diff[:, :2].max() < .0001 and diff[:, 2].max() < .0005 and diff[:, 3:].max() < .0002
print(f"PASS: {n} SVD poses, max error {diff[:, :2].max():.3g} m/s, "
      f"{diff[:, 2].max():.3g} rad/s, {diff[:, 3:].max():.3g} Nm")
