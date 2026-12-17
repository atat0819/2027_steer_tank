"""Exercise direct USB vision routing and read-only HI12 snapshot getters."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'RtosTask/remote_task.cpp').read_text(encoding='utf-8')
match = re.search(r'extern "C" void USB_Receive_Callback\([^{}]*\)\s*\{', source)
depth, end = 1, match.end()
while depth:
    depth += (source[end] == '{') - (source[end] == '}')
    end += 1
callback = source[match.start():end]
getter = re.search(r'extern "C" float HI12_USB_GetYawDeg\(void\)\s*\{[^}]+\}', source).group(0)
snapshot_getter = re.search(r'extern "C" void HI12_USB_GetSnapshot\(HI12_USB_Snapshot \*snapshot\)\s*\{[^}]+\}', source).group(0)
test = '''#include <cstdint>
#include <cassert>
volatile uint8_t g_bmi088_calibration_command;
struct {
    unsigned calls=0;
    const uint8_t *received=nullptr;
    uint32_t size=0;
    void ParseUsb(const uint8_t *data,uint32_t length) { ++calls; received=data; size=length; }
} vision_comm;
int critical=0;
#define taskENTER_CRITICAL() (++critical)
#define taskEXIT_CRITICAL() (--critical)
struct HI12_USB_Snapshot { float yaw_deg, pitch_deg, roll_deg, gyro_z_deg_s; };
struct {
    unsigned angle_reads=0, gyro_reads=0;
    float GetAngle(int axis) {
        assert(critical==1);
        ++angle_reads;
        return axis==2 ? -123.456f : (axis==1 ? 12.345f : (assert(axis==0), -6.789f));
    }
    float GetGyro(int axis) {
        assert(axis==2 && critical==1);
        ++gyro_reads;
        return 45.678f;
    }
} imu;
''' + getter + "\n" + snapshot_getter + "\n" + callback + r'''
int main() {
    uint8_t frame[]={'S','P',1,0,'C','X','c','x',0};
    USB_Receive_Callback(frame,sizeof(frame));
    assert(vision_comm.calls==1 && vision_comm.received==frame && vision_comm.size==sizeof(frame));
    assert(g_bmi088_calibration_command==0);
    USB_Receive_Callback(nullptr,0);
    assert(vision_comm.calls==2 && vision_comm.received==nullptr && vision_comm.size==0);
    assert(g_bmi088_calibration_command==0);
    assert(HI12_USB_GetYawDeg()==-123.456f && critical==0 && imu.angle_reads==1 && imu.gyro_reads==0);
    HI12_USB_GetSnapshot(nullptr);
    assert(critical==0 && imu.angle_reads==1 && imu.gyro_reads==0);
    HI12_USB_Snapshot snap{};
    HI12_USB_GetSnapshot(&snap);
    assert(critical==0 && imu.angle_reads==4 && imu.gyro_reads==1);
    assert(snap.yaw_deg==-123.456f && snap.pitch_deg==12.345f && snap.roll_deg==-6.789f && snap.gyro_z_deg_s==45.678f);
}
'''
with tempfile.TemporaryDirectory(prefix='bmi088_command_', dir=root/'tests/build') as temporary:
    cpp = Path(temporary)/'command.cpp'
    binary = Path(temporary)/'command.exe'
    cpp.write_text(test,encoding='utf-8')
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',cpp.as_posix(),'-o',binary.as_posix()],cwd=root,check=True)
    subprocess.run([str(binary)],check=True)
print('PASS direct USB class routing, binary C/X isolation and read-only HI12 snapshot getters')
