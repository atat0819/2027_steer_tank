"""Run actual image motor control and coordinate-transform blocks with host I/O."""
from pathlib import Path
import re
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
task = (root / "RtosTask/transfer_image_task.cpp").read_text(encoding="utf-8")
assert re.search(r"ALG::PID::PID\s+image_yaw_angle_pid\s*=", task), "construct the angle PID explicitly in the task"
assert re.search(r"ALG::PID::PID\s+image_yaw_speed_pid\s*=", task), "construct the speed PID explicitly in the task"
assert "world_target" not in task, "state machine owns the world heading target"
fsm = (root / "fsm/image_yaw_fsm.cpp").read_text(encoding="utf-8")
assert "dm3510_motor" not in fsm, "state machine must not call motor drivers"
assert "ALG::PID" not in fsm and "UpDate(" not in fsm and "pid_" not in fsm, "state machine only publishes targets; task calculates torque"
block = task[task.index("        // DM3510 Yaw"):re.search(r"^\s*(?:vTaskDelay|osDelay)\(", task, re.M).start()]
drive = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
a = drive.index("// 自旋时先在图传坐标系")
transform = drive[a:drive.index("/**************************************************************** */", a)]
host = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include "fsm/image_yaw_fsm.hpp"
#include "user/core/Alg/PID/pid.hpp"
#include "fsm/motor_recovery_fsm.hpp"
#include "user/core/Alg/UtilityFunction/SlopePlanning.hpp"
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
namespace BSP::Motor::DM { enum { MIT }; }
struct Motor {
    int on=0,off=0,controls=0,status=1;
    float angle=0,speed=0,torque=0;
    int getDriveStatus(int) { return status; }
    float getAngleRad(int) { return angle; }
    float getVelocityRads(int) { return speed; }
    void Off(int,int) { ++off; }
    void On(int,int) { ++on; }
    void ctrl_Mit(int,float,float,float kp,float kd,float t) {
        assert(kp==0 && kd==0); ++controls; torque=t;
    }
} dm3510_motor;
struct Imu {
    bool online=true; float yaw=90,rate=0;
    bool isConnected() { return online; }
    float GetAngle(int) { return yaw; }
    float GetGyro(int) { return rate; }
} imu;
struct { bool keyboard_online=true; int16_t mouse_x=0; } input;
struct { float relative_rad; bool ready; uint32_t tick; } image_yaw_feedback;
bool chassis_gyro_active=false;
bool valid_switches=true,double_down=false;
MotorRecoveryFSM image_yaw_recovery;
ALG::PID::PID image_yaw_angle_pid = {2,0,0,4,0,0};
ALG::PID::PID image_yaw_speed_pid = {.1f,0,0,.2f,0,0};
Class_Image_Yaw_FSM image_yaw_fsm;
bool yaw_calibrated=true;
Enum_Image_Yaw_State last_yaw_state=IMAGE_YAW_DISABLED;
enum { WATCHDOG_TASK_TRANSFER_IMAGE };
void Watchdog_RecordHeartbeat(int) {}
void cycle(uint32_t now) { MOTOR_BLOCK }
void near(float a,float b) { assert(std::fabs(a-b)<.0001f); }
void transform_test() {
    constexpr float CHASSIS_MAX_VX_M_S=3.75f,MAX_VY_M_S=2.5f;
    float vx_gimbal=1,vy_gimbal=0,vx_body=0,vy_body=0,yaw_offset_rad=0,phase_comp=0;
    Alg::Utility::SlopePlanning ramp_vx(100,100),ramp_vy(100,100);
    struct { float relative_rad; } image_yaw;
    chassis_gyro_active=true;
    for (float angle : {0.f,1.57079632679f,-1.57079632679f,3.14159265359f}) {
        image_yaw.relative_rad=angle;
        TRANSFORM_BLOCK
        const float scale=std::max(1.f,3.75f*std::fabs(std::sin(angle))/2.5f);
        near(vx_body,3.75f*std::cos(angle)/scale);
        near(vy_body,-3.75f*std::sin(angle)/scale);
        near(std::hypot(vx_body,vy_body),3.75f/scale);
    }
    vx_gimbal=0;vy_gimbal=1;image_yaw.relative_rad=1.57079632679f;
    TRANSFORM_BLOCK
    near(vx_body,2.5f);near(vy_body,0);
}
int main() {
    ImageYawInput feedback{};
    feedback.motor_enabled=feedback.imu_online=true;
    feedback.max_speed_rad_s=4;
    Class_Image_Yaw_FSM uncalibrated;
    uncalibrated.Init(0); uncalibrated.Update(feedback);
    assert(uncalibrated.Get_State()==IMAGE_YAW_DISABLED);
    image_yaw_fsm.Init(0);
    input.keyboard_online=false;
    cycle(100);assert(dm3510_motor.off==1 && dm3510_motor.controls==0);
    assert(!image_yaw_feedback.ready); // Uncalibrated never generates torque.
    input.keyboard_online=true;
    cycle(105);assert(image_yaw_feedback.ready);near(dm3510_motor.torque,0);
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_HOME_HOLD);
    near(image_yaw_fsm.Get_Target_Angle(),0);
    chassis_gyro_active=true;
    cycle(110);near(image_yaw_fsm.Get_Target_Angle(),1.57079632679f);near(dm3510_motor.torque,0);
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_WORLD_CONTROL);
    imu.yaw=100;cycle(115);assert(dm3510_motor.torque<0);
    input.mouse_x=100;float before=image_yaw_fsm.Get_Target_Angle();cycle(120);assert(image_yaw_fsm.Get_Target_Angle()<before);
    input.mouse_x=0;before=image_yaw_fsm.Get_Target_Angle();cycle(125);near(image_yaw_fsm.Get_Target_Angle(),before);
    imu.online=false;int sent=dm3510_motor.controls;cycle(130);
    assert(!image_yaw_feedback.ready && image_yaw_fsm.Get_State()==IMAGE_YAW_DISABLED && dm3510_motor.controls==sent+1);
    near(dm3510_motor.torque,0);
    chassis_gyro_active=false;imu.online=true;dm3510_motor.angle=.3f;
    cycle(135);assert(dm3510_motor.torque<0); // Non-spin returns to the chassis front.
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_HOME_HOLD);
    near(image_yaw_fsm.Get_Target_Angle(),0);
    near(dm3510_motor.torque,-.06f);
    image_yaw_angle_pid.setK(4,0,0);cycle(136);
    near(dm3510_motor.torque,-.12f); // Task PID object directly determines the torque.
    image_yaw_angle_pid.setK(2,0,0);
    dm3510_motor.status=0;cycle(300);assert(dm3510_motor.on==1);
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_DISABLED);
    double_down=true;cycle(400);assert(dm3510_motor.off==2);
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_DISABLED);
    assert(image_yaw_angle_pid.getOutput()==0 && image_yaw_speed_pid.getOutput()==0);
    double_down=false;dm3510_motor.status=1;dm3510_motor.angle=0;
    chassis_gyro_active=true;imu.yaw=179;cycle(405);
    imu.yaw=-179;cycle(410);assert(dm3510_motor.torque<0);
    // Safety transitions send Off immediately even within the last 100 ms window.
    double_down=true;cycle(411);assert(dm3510_motor.off==3);
    cycle(412);assert(dm3510_motor.off==3);
    cycle(511);assert(dm3510_motor.off==4);
    double_down=false;chassis_gyro_active=false;dm3510_motor.status=0;
    cycle(512);assert(dm3510_motor.on==2);
    cycle(513);assert(dm3510_motor.on==2);
    cycle(612);assert(dm3510_motor.on==3);
    dm3510_motor.status=1;cycle(613);
    sent=dm3510_motor.controls;
    dm3510_motor.status=8;cycle(614);
    dm3510_motor.status=255;cycle(715);
    assert(dm3510_motor.on==3 && dm3510_motor.off==4 && dm3510_motor.controls==sent+2);
    near(dm3510_motor.torque,0); // Unknown/fault feedback: zero MIT polling, never blind On.
    // Drive enabling remains available while the motion controller is uncalibrated.
    yaw_calibrated=false;
    image_yaw_angle_pid.setK(0,0,0);
    image_yaw_speed_pid.setK(0,0,0);image_yaw_speed_pid.setMax(0);
    image_yaw_fsm.Init(715);
    dm3510_motor.status=0;cycle(800);assert(dm3510_motor.on==4);
    dm3510_motor.status=1;cycle(805);
    assert(image_yaw_fsm.Get_State()==IMAGE_YAW_DISABLED);
    assert(dm3510_motor.controls==sent+3);near(dm3510_motor.torque,0);
    input.keyboard_online=false;cycle(806);assert(dm3510_motor.off==5);
    transform_test();
}
'''
host = host.replace("MOTOR_BLOCK", block).replace("TRANSFORM_BLOCK", transform)
with tempfile.TemporaryDirectory(prefix="image-yaw-") as directory:
    cpp, exe = Path(directory)/"test.cpp", Path(directory)/"test.exe"
    cpp.write_text(host, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-I", root.as_posix(), cpp.as_posix(),
        (root/"user/core/Alg/PID/pid.cpp").as_posix(),
        (root/"fsm/image_yaw_fsm.cpp").as_posix(),
        (root/"user/core/Alg/FSM/alg_fsm.cpp").as_posix(),
        (root/"user/core/Alg/UtilityFunction/SlopPlanning.cpp").as_posix(),
        "-o", exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: disabled calibration, home/world control, mouse target, faults, and image/body transforms")
