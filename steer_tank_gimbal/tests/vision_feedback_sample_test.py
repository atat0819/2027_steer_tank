"""Run the production camera-feedback sampling block, including its safety gates."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
begin = source.index("        BMI088_State camera_imu{};")
sample = source[begin:source.index("        Watchdog_RecordHeartbeat(WATCHDOG_TASK_CAN_SEND);", begin)]
program = r'''
#include <cassert>
#include <cmath>
#include <limits>
#include "rs485_protocol.hpp"
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
constexpr float Rad(float deg) { return deg * 0.017453292519943295f; }
float DegreesToRadians(float deg) { return Rad(deg); }
constexpr float PITCH_ENCODER_HORIZONTAL_RAD = Rad(46.7f);
namespace Remote { enum { UP=1, DOWN=2, MIDDLE=3 }; }
struct { uint8_t s1=3,s2=3; } remote_input;
bool remote_enabled=true,valid_switches=true,imu_online_stub=true;
uint8_t yaw_drive_status=1,pitch_drive_status=1;
unsigned startup_protect=500;
struct BMI088_State { float quaternion[4]; } imu_state{{2,0,0,0}};
const BMI088_State *snapshot;
uint8_t BMI088_GetState(BMI088_State *out) { snapshot=out; *out=imu_state; return imu_online_stub; }
struct Motor {
    float angle;
    bool online=true;
    float getAngleRad(unsigned slot) { assert(slot==1); return angle; }
    bool isConnected(unsigned slot,unsigned id) { assert(slot==1 && (id==7 || id==8)); return online; }
} yaw_motor{Rad(25)},pitch_motor{Rad(48.7f)};
struct { bool held=true; bool IsRightButtonHeld() { return held; } } input_dispatcher;
BoardLink::GimbalData captured;
void Gimbal485_UpdateFeedback(const BoardLink::GimbalData &data) { captured=data; }
void vofa_send_imu(const BMI088_State &bmi) { assert(&bmi==snapshot); }
void sample() {
SAMPLE
}
int main() {
    sample();
    assert(captured.mode==1 && captured.valid_flags==7 && captured.q[0]==1);
    assert(std::fabs(captured.yaw_encoder-Rad(1))<1e-6f);
    assert(std::fabs(captured.pitch_encoder-Rad(2))<1e-6f);
    input_dispatcher.held=false; sample(); assert(captured.mode==0);
    remote_input.s1=remote_input.s2=Remote::UP;
    sample(); assert(captured.mode==1);
    remote_input.s2=Remote::MIDDLE; input_dispatcher.held=true;
    sample(); assert(captured.mode==0);
    remote_input.s1=remote_input.s2=Remote::MIDDLE;
    remote_enabled=false; sample(); assert(captured.mode==0);
    remote_enabled=true; valid_switches=false; sample(); assert(captured.mode==0);
    valid_switches=true; startup_protect=499; sample(); assert(captured.mode==0);
    startup_protect=500; yaw_drive_status=0; sample(); assert(captured.mode==0);
    yaw_drive_status=1; pitch_drive_status=2; sample(); assert(captured.mode==0);
    pitch_drive_status=1; yaw_motor.online=false; sample();
    assert(captured.mode==0 && captured.valid_flags==5 && captured.yaw_encoder==0);
    yaw_motor.online=true; pitch_motor.online=false; sample();
    assert(captured.mode==0 && captured.valid_flags==3 && captured.pitch_encoder==0);
    pitch_motor.online=true; imu_online_stub=false; sample();
    assert(captured.mode==0 && captured.valid_flags==6);
    imu_online_stub=true; imu_state.quaternion[0]=std::numeric_limits<float>::quiet_NaN();
    sample(); assert(captured.mode==0 && captured.valid_flags==6 && captured.q[0]==0);
    imu_state.quaternion[0]=2; yaw_motor.angle=std::numeric_limits<float>::infinity();
    sample(); assert(captured.mode==0 && captured.valid_flags==5 && captured.yaw_encoder==0);
}
'''.replace("SAMPLE", sample)
with tempfile.TemporaryDirectory(prefix="vision_feedback_") as directory:
    cpp = Path(directory) / "test.cpp"
    binary = Path(directory) / "test.exe"
    cpp.write_text(program, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-I", str(root.parent), str(cpp), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PASS: camera feedback normalization, relative radians, RMB/double-UP and startup/offline/drive/IMU gates")
