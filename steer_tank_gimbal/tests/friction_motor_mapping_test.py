"""Exercise the actual DJI driver and task fragments with left/right/bottom IDs 2/3/4."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return (ROOT / path).read_text(encoding="utf-8-sig")


def without_includes(source):
    return re.sub(r'^#include[^\n]*', '', source, flags=re.M)


gimbal = read("RtosTask/gimbal_task.cpp")
remote = read("RtosTask/remote_control_task.cpp")
can_task = read("RtosTask/can_send_task.cpp")
declarations = gimbal[gimbal.index("const uint8_t feeder_motor_idxs"):gimbal.index("using Remote")]
feedback = gimbal[gimbal.index("void DJI3508_feedback() {"):gimbal.index("float hz_to_rotor_angle_per_frame")]
send = gimbal[gimbal.index("feeder_motor.setCAN((int16_t)feeder_out"):gimbal.index("Watchdog_RecordHeartbeat")]
stop_begin = remote.index("            feeder_motor.setCAN(0, 1);")
stop_end = remote.index("            friction_motor.sendCAN();", stop_begin) + len("            friction_motor.sendCAN();")
stop = remote[stop_begin:stop_end]
rx_begin = can_task.index("fdcan2.register_rx_callback")
rx = can_task[rx_begin:].split("});", 1)[0].split("{", 1)[1]
state_type = re.search(r'typedef struct\s*\{[^}]+\}\s*DJI3508_State_t;', read("RtosTask/gimbal_task.hpp")).group()

program = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
uint32_t HAL_GetTick() { return 500U; }
namespace HAL::FDCAN {
enum class FdcanDeviceId { HAL_Fdcan1, HAL_Fdcan2, HAL_Fdcan3 };
struct Frame { uint32_t id=0; uint8_t dlc=0; uint8_t data[64]{};
    bool is_extended_id=false, is_remote_frame=false; };
struct Device { Frame last; int count=0;
    bool send(const Frame &frame) { last=frame; ++count; return true; } };
struct Bus { Device devices[3];
    Device &get_device(FdcanDeviceId id) { return devices[static_cast<unsigned>(id)]; } };
Bus &get_fdcan_bus_instance() { static Bus bus; return bus; }
}
'''
program += without_includes(read("user/core/BSP/Common/StateWatch/state_watch.hpp"))
program += without_includes(read("user/core/BSP/Common/StateWatch/state_watch.cpp"))
program += without_includes(read("user/core/BSP/Motor/MotorBase.hpp"))
program += without_includes(read("user/core/BSP/Motor/Dji/DjiMotor.hpp"))
program += declarations + state_type + '\nDJI3508_State_t dji3508_state[4];\n' + feedback
program += '\nvoid receive(const HAL::FDCAN::Frame &frame) {' + rx + '\n}\n'
program += '\nvoid drive() { float feeder_out=444, left_out=-222, right_out=111, bottom_out=333;\n' + send + '\n}\n'
program += '\nvoid stop() {\n' + stop + '\n}\n'
program += r'''
int main() {
    using namespace HAL::FDCAN;
    auto &can2=get_fdcan_bus_instance().get_device(FdcanDeviceId::HAL_Fdcan2);
    auto &can3=get_fdcan_bus_instance().get_device(FdcanDeviceId::HAL_Fdcan3);
    Frame f{}; f.dlc=8;
    for (int id=2; id<=4; ++id) {
        f.id=0x200+id;
        const int16_t speed=-1000*id;
        f.data[0]=id; f.data[1]=0;
        f.data[2]=speed>>8; f.data[3]=speed&255;
        f.data[6]=20+id;
        receive(f);
    }
    assert(friction_motor.isConnected(1,2));
    assert(friction_motor.isConnected(2,3));
    assert(friction_motor.isConnected(3,4));
    DJI3508_feedback();
    assert(dji3508_state[1].velocity_rpm==-2000);
    assert(dji3508_state[2].velocity_rpm==-3000);
    assert(dji3508_state[3].velocity_rpm==-4000);
    assert(dji3508_state[1].temperature==22);
    assert(dji3508_state[2].temperature==23);
    assert(dji3508_state[3].temperature==24);
    f.id=0x201; f.data[2]=0; f.data[3]=0; receive(f);
    f.id=0x205; f.data[2]=0; f.data[3]=0; receive(f);
    assert(friction_motor.getVelocityRpm(1)==-2000);
    assert(friction_motor.getVelocityRpm(2)==-3000);
    assert(friction_motor.getVelocityRpm(3)==-4000);
    drive();
    const uint8_t expected[8]={0,0,0xff,0x22,0,111,1,0x4d};
    assert(can2.count==1 && can2.last.id==0x200 && can2.last.dlc==8);
    assert(std::memcmp(can2.last.data,expected,8)==0);
    assert(can3.count==1 && can3.last.data[0]==1 && can3.last.data[1]==0xbc);
    stop();
    const uint8_t zero[8]{};
    assert(can2.count==2 && std::memcmp(can2.last.data,zero,8)==0);
    assert(can3.count==2 && std::memcmp(can3.last.data,zero,8)==0);
}
'''
with tempfile.TemporaryDirectory(prefix="friction_mapping_") as directory:
    source = Path(directory) / "test.cpp"
    exe = Path(directory) / "test.exe"
    source.write_text(program, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", source.as_posix(), "-o", exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: CAN2 IDs 2/3/4 feedback, command bytes and offline zeroing; CAN3 feeder stays independent")
