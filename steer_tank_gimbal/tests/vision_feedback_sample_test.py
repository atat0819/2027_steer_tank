"""Run the production camera-feedback sampling block, including its safety gates."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
begin = source.index("        float camera_q[4];")
sample = source[begin:source.index("        Watchdog_RecordHeartbeat(WATCHDOG_TASK_CAN_SEND);", begin)]
program = r'''
#include <cassert>
#include <cmath>
#include <limits>
#include "rs485_protocol.hpp"
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
constexpr float Rad(float deg) { return deg * 0.017453292519943295f; }
constexpr float RAD_TO_DEG = 57.29577951308232f;
float DegreesToRadians(float deg) { return Rad(deg); }
constexpr float PITCH_ENCODER_HORIZONTAL_RAD = Rad(-70.37f);
namespace Remote { enum { UP=1, DOWN=2, MIDDLE=3 }; }
struct { uint8_t s1=3,s2=3; } remote_input;
bool remote_enabled=true,valid_switches=true,imu_online_stub=true;
uint8_t yaw_drive_status=1,pitch_drive_status=1;
unsigned startup_protect=500;
uint32_t HAL_GetTick() { return 100; }
struct {
    float quaternion[4]{2,0,0,0};
    float GetQuaternion(int i) { return quaternion[i]; }
    float GetAngle(int i) { assert(i==1); return 9; }
    float GetGyro(int i) { assert(i==0); return 10; }
    unsigned GetFrameCount() { return 1; }
    unsigned GetLastFrameMs() { return imu_online_stub ? 1 : 0; }
} imu;
struct Motor {
    float angle;
    bool online=true;
    float getAngleRad(unsigned slot) { assert(slot==1); return angle; }
    bool isConnected(unsigned slot,unsigned id) { assert(slot==1 && (id==7 || id==8)); return online; }
} yaw_motor{Rad(25)},pitch_motor{Rad(-72.37f)};
struct { bool held=true; bool IsRightButtonHeld() { return held; } } input_dispatcher;
BoardLink::GimbalData captured;
void Gimbal485_UpdateFeedback(const BoardLink::GimbalData &data) { captured=data; }
float pitch_target_angle=-1, pitch_target_speed=2, pitch_current_angle=-3, pitch_current_speed=4;
float pitch_control_output=5;
struct { float torque_nm=6, angle_deg=7, angle_rad=7, velocity_rads=8; } dm4340_state[2];
struct { float pitch_rad=9, pitch_speed_rad_s=10; } pitch_imu_sample;
bool pitch_imu_online=true, pitch_using_encoder=false;
bool last_motor_enabled=false;
struct { uint8_t state=3; } pitch_id_exc;
void vofa_send_pitch_id_sample(float t, float ca, float cs, float cmd_t, float fb_t,
                               float enc_a, float enc_v, float imu_a, float imu_v,
                               float tgt_a, float tgt_v, bool imu_on, bool use_enc,
                               bool motor_en, uint8_t id_state) {
    assert(std::fabs(t-0.1f)<1e-6f && std::fabs(ca-(-3*RAD_TO_DEG))<1e-4f && std::fabs(cs-(4*RAD_TO_DEG))<1e-4f && cmd_t==5 && fb_t==6);
    assert(enc_a==7 && std::fabs(enc_v-(8*RAD_TO_DEG))<1e-4f && imu_a==9 && imu_v==10 && std::fabs(tgt_a-(-1*RAD_TO_DEG))<1e-4f && std::fabs(tgt_v-(2*RAD_TO_DEG))<1e-4f);
    assert(imu_on && !use_enc && id_state==3);
    last_motor_enabled = motor_en;
}
void sample() {
SAMPLE
}
int main() {
    sample();
    assert(last_motor_enabled);
    assert(captured.mode==1 && captured.valid_flags==7 && captured.q[0]==1);
    assert(std::fabs(captured.yaw_encoder-Rad(1))<1e-6f);
    assert(std::fabs(captured.pitch_encoder-Rad(-2))<1e-6f);
    imu.quaternion[2]=2; sample();
    assert(std::fabs(captured.q[2]-0.70710678f)<1e-6f);
    imu.quaternion[2]=0;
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
    yaw_drive_status=1; pitch_drive_status=2; sample(); assert(captured.mode==0 && !last_motor_enabled);
    pitch_drive_status=1; yaw_motor.online=false; sample();
    assert(captured.mode==0 && captured.valid_flags==5 && captured.yaw_encoder==0 && last_motor_enabled);
    yaw_motor.online=true; pitch_motor.online=false; sample();
    assert(captured.mode==0 && captured.valid_flags==3 && captured.pitch_encoder==0 && !last_motor_enabled);
    pitch_motor.online=true; imu_online_stub=false; sample();
    assert(captured.mode==0 && captured.valid_flags==6);
    imu_online_stub=true; imu.quaternion[0]=std::numeric_limits<float>::quiet_NaN();
    sample(); assert(captured.mode==0 && captured.valid_flags==6 && captured.q[0]==0);
    imu.quaternion[0]=2; yaw_motor.angle=std::numeric_limits<float>::infinity();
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
