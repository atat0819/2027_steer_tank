"""Run the actual CAN task control cycle with simulated motor feedback and a fixed budget."""
from pathlib import Path
import subprocess
import tempfile
from run_swerve_tests import CXX

root = Path(__file__).resolve().parents[1]
src = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")


def section(start, end):
    pos = src.index(start)
    return src[pos:src.index(end, pos)]


# Keep the real enable, STOP, gyro, steering, input transform, current and CAN divider branches.
control = section("float steer_encoder_rad[4]", "Chassis485_UpdateReferee(")
control = control[:control.index("power_strategy.Update(")] + "PowerMax=budget;\n" + \
          control[control.index("chassis_power_allocator.Allocate("):]
host = r'''
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "fsm/chassis_keyboard_fsm.hpp"
#include "fsm/chassis_fsm.hpp"
#include "fsm/control_input_selector.hpp"
#include "user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
#include "user/core/Alg/PowerControl/ChassisPowerAllocator.hpp"
#include "user/core/Alg/UtilityFunction/SlopePlanning.hpp"
#include "user/core/Alg/Filter/Filter.hpp"

using namespace ChassisConfig;
using std::isfinite;
using Alg::CalculationBase::SwerveForceControl;
using K = ChassisKeyboardFSM;
namespace BSP::REMOTE_CONTROL { using RemoteController=K; }
uint32_t tick=0;
uint32_t HAL_GetTick() { return tick; }
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
struct Motor {
    float speed[4]={},angle[4]={};
    bool ok[4]={true,true,true,true};
    int16_t raw[4]={};
    float getAngleRad(int id) { return angle[id-1]; }
    float getVelocityRads(int id) { return speed[id-1]; }
    bool isConnected(int id,int) { return ok[id-1]; }
    void setCAN(int16_t value,int id) { raw[id-1]=value; }
} chassis_motor,steer_motor;
void ControlTask() {}
unsigned sends=0;
void ChassisMotorSendCANChecked() { ++sends; }
struct ImageYawFeedback { float relative_rad; bool ready; };
ImageYawFeedback GetImageYawFeedback() { return {0.f,true}; }
enum { TRANSFER_IMAGE_TARGET_HOLD };
struct { int Get_State() { return TRANSFER_IMAGE_TARGET_HOLD; } } transfer_image_fsm;
struct { float wz; } ChassisData;
K keyboard_fsm;
Chassis_FSM chassis_fsm;
SwerveForceControl chassis_force;
ALG::PowerControl::ChassisPowerAllocator chassis_power_allocator;
Enum_Chassis_Mode last_mode=CHASSIS_STOP;
bool was_force_control_active=false, chassis_gyro_active=false;
uint8_t can_tx_div=0;
float current_speed_rads[4],chassis_velocity_feedback[3],motor_output[4],motor_output_pre[4],
      motor_target_speed[4],chassis_power_pred,wz_cmd,cmd[3];
''' + section("Alg::Utility::SlopePlanning ramp_vx(", "// 模板参数") + \
    section("float steer_angle[4]", 'extern "C" {') + \
    section("float poly_coeffs[6]", "// CorrectionConstant") + r'''
struct Input {
    ControlInputSource source=ControlInputSource::LOCAL;
    uint8_t s1=3,s2=3;
    uint16_t keyboard=0;
    int16_t mouse_x=0;
    bool yaw_mouse_active=false;
    float vx=0,vy=0,wz=0;
} input;
bool source_changed=false;
void cycle(float budget=80) {
    const float control_dt=.001f, yaw_offset_rad=0;
    float phase_comp=0,vx_body=0,vy_body=0,vx_gimbal=0,vy_gimbal=0,force_target[3]={};
    bool force_control_active=false;
    const bool CHASSIS_POWER_LIMIT_ENABLED=true;
    keyboard_fsm.Update(input.keyboard,input.s1==3 && input.s2==3,
                        input.source==ControlInputSource::LOCAL && !source_changed,tick++);
    const auto &keyboard_cmd=keyboard_fsm.GetCommand();
''' + control + r'''
    std::memcpy(cmd,force_target,sizeof(cmd));
    if (force_control_active) {
        assert(chassis_power_allocator.feasible && chassis_power_pred<=budget+.005f);
        for (int i=0;i<4;++i) {
            assert(std::abs(chassis_motor.raw[i])<=16384);
            assert(std::abs(steer_motor.raw[i])<=25000);
        }
    } else {
        for(int i=0;i<4;++i) assert(!chassis_motor.raw[i] && !steer_motor.raw[i]);
        for(float value:chassis_force.integral) assert(!value);
        for(float value:chassis_force.priority_amps) assert(!value);
        assert(ramp_vx.GetOut()==0 && ramp_vy.GetOut()==0);
    }
}
void near(float a,float b) { assert(std::isfinite(a) && std::fabs(a-b)<.0001f); }
float side_difference() {
    float value=0;
    for (int i=0;i<4;++i)
        value+=chassis_motor.raw[i]*drive_direction[i]*(i==0||i==3?-1.f:1.f);
    return value;
}
void feedback(float left,float right) {
    for (int i=0;i<4;++i) {
        const float speed=i==0 || i==3 ? left : right;
        chassis_motor.speed[i]=drive_direction[i]*speed*SwerveForceControl::REDUCTION_RATIO/
                               SwerveForceControl::WHEEL_RADIUS;
    }
}
int main() {
    for(int i=0;i<4;++i) steer_motor.angle[i]=steer_zero_rad[i];
    chassis_fsm.Init(); keyboard_fsm.Init();
    input.keyboard=K::KEY_W;
    for(unsigned t=0;t<K::KEY_DEBOUNCE_MS;++t) {cycle(); near(cmd[0],0);}
    for(int t=1;t<=340;++t) {
        cycle();
        near(cmd[0],std::min(CHASSIS_MAX_VX_M_S,t*KEYBOARD_SPEED_RAMP_STEP));
        near(cmd[1],0); near(cmd[2],0); near(side_difference(),0);
    }
    feedback(1.46f,1.54f);
    cycle();
    assert(side_difference()<0 && chassis_force.body_force[2]<0);
    for (float a:steer_target) near(a,0);
    feedback(1.5f,1.5f);
    for (int count:{6,7,160,-160}) {
        input.mouse_x=count; cycle();
        if (count==6) near(cmd[2],0);
        else {
            assert(side_difference()*count<0 && cmd[2]*count<0);
            assert(chassis_force.body_force[2]*count<0);
        }
    }
    input.yaw_mouse_active=true;
    cycle(); near(cmd[2],0);
    for(float a:steer_target) near(a,0);
    input.yaw_mouse_active=false;
    cycle(); near(cmd[2],MAX_WZ_RAD_S);
    input.mouse_x=0;
    for(int i=0;i<10;++i) cycle();
    feedback(2.47f,2.49f);
    for(int i=0;i<20;++i) cycle();
    assert(chassis_force.integral[2]<0);
    if (!(can_tx_div&1)) cycle();
    const unsigned last_send=sends;
    chassis_motor.ok[2]=false; cycle();
    assert(sends==last_send+1 && !was_force_control_active);
    chassis_motor.ok[2]=true; feedback(0,0);
    cycle(); near(cmd[0],KEYBOARD_SPEED_RAMP_STEP);
    steer_motor.angle[1]=NAN; cycle(); assert(!was_force_control_active);
    steer_motor.angle[1]=steer_zero_rad[1];
    source_changed=true; cycle(); assert(!was_force_control_active);
    source_changed=false; input.source=ControlInputSource::NONE;
    cycle(); assert(!was_force_control_active);
    input.source=ControlInputSource::LOCAL; input.keyboard=K::KEY_A;
    for(int i=0;i<50;++i) cycle();
    assert(cmd[1]>0 && cmd[0]==0);
    input.keyboard=K::KEY_D;
    for(int i=0;i<=20;++i) cycle();
    near(cmd[1],-KEYBOARD_SPEED_RAMP_STEP);
    input.keyboard=K::KEY_CTRL;
    cycle(); assert(chassis_gyro_active);
    near(cmd[2],GYRO_SPIN_WZ_RAD_S);
    near(cmd[0],cmd[2]*GYRO_CENTER_Y_MM*.001f);
    input.s1=input.s2=1;
    input.wz=.5f; input.vx=-1;
    cycle(); near(cmd[0],-CHASSIS_MAX_VX_M_S); near(cmd[2],-MAX_WZ_RAD_S/2);
    input.s1=input.s2=2;
    cycle(); assert(!was_force_control_active);
    std::puts("PASS: task WASD, mouse, RMB, Ctrl spin, remote, power, motor signs, fault resets, CAN divider");
}
'''
with tempfile.TemporaryDirectory(prefix="swerve-drive-") as directory:
    work = Path(directory)
    (work / "main.h").write_text("#pragma once\n#include <cstdint>\nuint32_t HAL_GetTick();\n")
    cpp, exe = work / "task.cpp", work / "task.exe"
    cpp.write_text(host, encoding="utf-8")
    files = ["fsm/chassis_fsm.cpp", "fsm/chassis_keyboard_fsm.cpp", "user/core/Alg/PID/pid.cpp",
             "user/core/Alg/FSM/alg_fsm.cpp", "user/core/Alg/Filter/Filter.cpp",
             "user/core/Alg/UtilityFunction/SlopPlanning.cpp"]
    subprocess.run([*CXX, "-std=c++17", "-I", str(root), "-I", str(root/"user/core"), "-I", str(work),
                    str(cpp), *[str(root/f) for f in files], "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
