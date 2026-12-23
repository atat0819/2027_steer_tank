"""Exercise the actual image FSM and image-task scheduling without moving hardware."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
header = root / "fsm/transfer_image_fsm.hpp"
assert header.stat().st_size, "Missing transfer-image FSM implementation"
assert (root / "RtosTask/transfer_image_task.cpp").is_file(), "Missing chassis transfer-image task"
task = (root / "RtosTask/transfer_image_task.cpp").read_text(encoding="utf-8")
remote_task = (root / "RtosTask/remote_task.cpp").read_text(encoding="utf-8")
assert "transfer_image_fsm.Update(" in task, "Image task must run the servo control logic"
assert "servo." not in remote_task
assert "servo.GetAngle(" not in task and "servo.RequestAngle(" not in task
begin = task.index("        // 图传舵机：")
end = task.index("        // DM3510 Yaw", begin)
scheduling = task[begin:end].replace("chassis_gyro_active", "false")

servo_stub = r'''
struct Servo {
    struct Frame { bool released; float angle; };
    std::vector<Frame> frames;
    bool accept=true;
    unsigned attempts=0;
    bool SetAngle(float target) {
        ++attempts;
        if (!accept) return false;
        frames.push_back({false,target}); return true;
    }
    bool Release() {
        ++attempts;
        if (!accept) return false;
        frames.push_back({true,0}); return true;
    }
};
'''

checks = r'''
#include <cassert>
#include <cstdint>
#include <vector>
#include "fsm/transfer_image_fsm.hpp"
uint32_t tick=0;
uint32_t HAL_GetTick() { return tick; }
struct ControlInputSnapshot { bool keyboard_online; uint8_t s1,s2; uint16_t keyboard; };
ControlInputSnapshot selected_input{};
ControlInputSnapshot GetControlInputSnapshot() { return selected_input; }
struct Remote {
    static constexpr uint8_t UP=1, DOWN=2, MIDDLE=3;
    static constexpr uint16_t KEY_B=1U<<15;
};
''' + servo_stub + r'''
void check_fsm() {
    Class_Transfer_Image_FSM f;
    f.Init();
    f.Update(true,true,false,0);
    f.Mark_Command_Sent(0);
    f.Update(true,true,false,1000);
    assert(f.Get_State()==TRANSFER_IMAGE_HOME_HOLD);
    f.Update(true,true,true,1100);
    f.Update(true,true,false,3000);
    assert(f.Need_Send_Command() && f.Get_State()==TRANSFER_IMAGE_MOVING_TO_TARGET);
    f.Mark_Command_Sent(3000);
    f.Update(true,true,true,3100);
    f.Mark_Command_Sent(3100);
    f.Update(true,true,false,4000);
    assert(f.Get_State()==TRANSFER_IMAGE_RETURNING_HOME);
    f.Update(true,true,false,4100);
    assert(f.Get_State()==TRANSFER_IMAGE_HOME_HOLD);
    f.Update(true,true,true,UINT32_MAX-100);
    f.Mark_Command_Sent(UINT32_MAX-100);
    f.Update(true,true,false,898);
    assert(f.Get_State()==TRANSFER_IMAGE_MOVING_TO_TARGET);
    f.Update(true,true,false,899);
    assert(f.Get_State()==TRANSFER_IMAGE_TARGET_HOLD);
}
struct Scenario {
    Servo servo;
    Class_Transfer_Image_FSM transfer_image_fsm;
    bool remote_online=false, watchdog_locked=false;
    uint8_t s1=Remote::DOWN, s2=Remote::DOWN;
    uint16_t keyboard=0;
    Scenario() { transfer_image_fsm.Init(); }
    void cycle(uint32_t now_tick) {
        tick=now_tick;
        selected_input={remote_online && !watchdog_locked,s1,s2,keyboard};
''' + scheduling + r'''
    }
};
int main() {
    check_fsm();
    Scenario s;
    s.cycle(0);
    assert(s.servo.frames.size()==1 && s.servo.frames.back().released);
    s.cycle(100); assert(s.servo.frames.size()==1);
    s.remote_online=true; s.s1=s.s2=Remote::MIDDLE; s.keyboard=Remote::KEY_B;
    s.cycle(110);
    assert(s.servo.frames.size()==2 && !s.servo.frames.back().released && s.servo.frames.back().angle==0);
    s.cycle(120); assert(s.servo.frames.size()==2);
    s.keyboard=0; s.cycle(130);
    s.keyboard=Remote::KEY_B; s.cycle(140);
    assert(s.servo.frames.size()==3 && s.servo.frames.back().angle==90);
    s.cycle(1139);
    assert(s.transfer_image_fsm.Get_State()==TRANSFER_IMAGE_MOVING_TO_TARGET);
    s.cycle(1140);
    assert(s.transfer_image_fsm.Get_State()==TRANSFER_IMAGE_TARGET_HOLD && s.servo.frames.size()==3);
    s.s1=Remote::UP; s.cycle(1170);
    assert(s.servo.frames.back().angle==0 && s.servo.frames.size()==4);
    s.s1=Remote::MIDDLE; s.cycle(1180);
    assert(s.servo.frames.size()==4);
    s.keyboard=0; s.cycle(1190);
    s.keyboard=Remote::KEY_B; s.cycle(1200);
    assert(s.servo.frames.back().angle==90);
    s.watchdog_locked=true; s.cycle(1210);
    assert(s.servo.frames.back().released);
    s.watchdog_locked=false; s.cycle(1220);
    assert(!s.servo.frames.back().released && s.servo.frames.back().angle==0);
    s.s1=0; s.cycle(1230); assert(s.servo.frames.back().released);

    Scenario busy;
    busy.remote_online=true; busy.s1=busy.s2=Remote::MIDDLE;
    busy.servo.accept=false;
    busy.cycle(0); busy.cycle(20);
    assert(busy.servo.frames.empty() && busy.servo.attempts==2);
    busy.servo.accept=true; busy.cycle(22);
    assert(busy.servo.frames.size()==1 && busy.servo.frames.back().angle==0);
    busy.cycle(24); assert(busy.servo.frames.size()==1);
    busy.keyboard=Remote::KEY_B; busy.servo.accept=false; busy.cycle(30);
    assert(busy.transfer_image_fsm.Get_Target_Angle()==90);
    busy.s1=busy.s2=Remote::DOWN; busy.cycle(40);
    busy.servo.accept=true; busy.cycle(42);
    assert(busy.servo.frames.size()==2 && busy.servo.frames.back().released);
    busy.s1=busy.s2=Remote::MIDDLE; busy.cycle(50);
    assert(busy.servo.frames.size()==3 && busy.servo.frames.back().angle==0);
    for (const auto &frame : busy.servo.frames) assert(frame.released || frame.angle==0);
    busy.transfer_image_fsm.Init();
    busy.cycle(60);
    assert(busy.servo.frames.size()==4 && !busy.servo.frames.back().released && busy.servo.frames.back().angle==0);
}
'''

with tempfile.TemporaryDirectory(prefix="transfer_image_fsm_") as directory:
    work = Path(directory)
    (work / "test.cpp").write_text(checks, encoding="utf-8")
    exe = work / "test.exe"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", root.as_posix(),
        (work / "test.cpp").as_posix(), (root / "fsm/transfer_image_fsm.cpp").as_posix(),
        (root / "user/core/Alg/FSM/alg_fsm.cpp").as_posix(), "-o", exe.as_posix()
    ], check=True)
    subprocess.run([str(exe)], check=True)
print("PWM timing, B states, release priority, retry and task scheduling passed")
