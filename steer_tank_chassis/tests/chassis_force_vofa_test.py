"""Execute actual steering VOFA telemetry capture/publication and UART7 JustFloat transport."""
from pathlib import Path
import re
import subprocess
import tempfile
from run_swerve_tests import CXX

ROOT=Path(__file__).resolve().parents[1]
source=(ROOT/"RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
code=re.sub(r"/\*.*?\*/|//[^\n]*","",source,flags=re.S)
assert "get_uart7().transmit_dma(" in code
assert "power_channels" not in source, "retired power-meter telemetry must be removed"

start=source.rindex("void vofa_send(float x1")
uart7=source[start:source.index("\n}",start)+2]
start=source.index("        const uint8_t page = chassis_vofa_page;")
publish=source[start:source.index(");",source.index("        vofa_send(",start))+2]
prefix=re.sub(r"/\*.*?\*/|//[^\n]*","",source[:start],flags=re.S)
assert prefix.count("{")-prefix.count("}")==2
assert "vofa_sendN_uart7" not in code and "vofa_send(" in publish
assert "last_force_vofa_tick" not in code, "send once per task iteration"
assert "power_meter" not in publish and "PowerData" not in publish, \
    "steering stream must not depend on power-meter frames"

assert 'steer_encoder_rad[i] = steer_motor.getAngleRad(steer_id);' in code
assert 'steer_direction[i] * (steer_encoder_rad[i] - steer_zero_rad[i])' in code
validity=source[source.index('const bool steer_valid ='):source.index('wheel_feedback_valid = wheel_feedback_valid')]

filters=re.search(r'LPFFilter steer_speed_filter\[4\].*?;',source)
assert filters and 'steer_speed_pid[i].UpDate(speed_target, steer_speed[i])' in code

host=r'''
#include "user/core/Alg/Filter/Filter.hpp"
'''+filters[0]+r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
using Alg::CalculationBase::SwerveForceControl;
constexpr float DEG_TO_RAD=M_PI/180.0f;
uint8_t chassis_vofa_page=0;
bool force_control_active=true;
SwerveForceControl chassis_force;
float force_target[3]={.7f,-1.4f,.9f},chassis_velocity_feedback[3]={.5f,-1.1f,.2f};
constexpr float drive_direction[4]={1,-1,-1,1};
float motor_target_speed[4],current_speed_rads[4],motor_output_pre[4],motor_output[4];
float steer_angle[4]={},steer_zero_rad[4]={},steer_encoder_rad[4]={},steer_speed[4]={};

enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
struct { int gState=HAL_UART_STATE_READY; } huart7;
uint8_t *active=nullptr;
unsigned sends=0,length=0;
namespace HAL::UART {
struct Data { uint8_t *buffer; uint16_t size; };
struct Bus {
    Bus &get_uart7(){return *this;}
    bool transmit_dma(const Data &tx) {
        assert(huart7.gState==HAL_UART_STATE_READY);
        active=tx.buffer;length=tx.size;++sends;huart7.gState=HAL_UART_STATE_BUSY_TX;return true;
    }
} bus;
Bus &get_uart_bus_instance(){return bus;}
}
'''+uart7+r'''
void sample(bool wheel_feedback_valid,bool id3_online) {
    bool steer_feedback_valid[4]={};
    for(int i=0;i<4;++i) {
        using std::isfinite;
        const bool steer_online = i==2 ? id3_online : wheel_feedback_valid;
        '''+validity+r'''

    }
'''+publish+r'''
}
float channel(unsigned index) {
    float value;std::memcpy(&value,active+index*sizeof(float),sizeof(value));return value;
}
void near(float actual,float expected) {
    assert(std::isfinite(actual)&&std::fabs(actual-expected)<.0001f);
}
int main() {
    const float expected[8]={251,225,134,278,252,224,133,279};
    for(unsigned i=0;i<4;++i) {
        steer_zero_rad[i]=expected[i]*DEG_TO_RAD;
        steer_encoder_rad[i]=expected[i+4]*DEG_TO_RAD;
        steer_angle[i]=steer_zero_rad[i]-steer_encoder_rad[i];
    }
    sample(true,true);assert(sends==1&&length==36);
    for(unsigned i=0;i<8;++i) near(channel(i),expected[i]);
    const uint8_t tail[4]={0,0,0x80,0x7f};assert(std::memcmp(active+32,tail,4)==0);
    uint8_t saved[36];std::memcpy(saved,active,36);
    sample(false,false);assert(sends==1&&std::memcmp(active,saved,36)==0);
    huart7.gState=HAL_UART_STATE_READY;
    sample(true,true);assert(sends==2);
    for(unsigned i=0;i<4;++i) near(channel(i),expected[i]);
    huart7.gState=HAL_UART_STATE_READY;
    sample(true,false);assert(sends==3);
    for(unsigned i=0;i<4;++i) near(channel(i+4),i==2 ? 0 : expected[i+4]);
    huart7.gState=HAL_UART_STATE_READY;
    sample(false,false);assert(sends==4);
    for(unsigned i=0;i<8;++i) near(channel(i),i<4 ? expected[i] : 0);
    huart7.gState=HAL_UART_STATE_READY;
    for(int i=0;i<4;++i) steer_speed[i]=i+1;
    sample(true,true);
    for(int i=0;i<4;++i) near(steer_speed[i],i+1);
    huart7.gState=HAL_UART_STATE_READY;
    for(int i=0;i<4;++i) steer_speed[i]=-(i+1);
    sample(true,true);
    for(int i=0;i<4;++i) near(steer_speed[i],-.6f*(i+1));
    for(int i=0;i<4;++i) {
        const float flip=i%2 ? -1.f : 1.f;
        steer_angle[i]=i%2 ? M_PI : 0.f;
        motor_target_speed[i]=flip*2.f/SwerveForceControl::WHEEL_RADIUS;
        current_speed_rads[i]=flip*(1.f+.1f*i)/SwerveForceControl::WHEEL_RADIUS;
        motor_output_pre[i]=flip*drive_direction[i]*SwerveForceControl::RAW_PER_AMP*(3+i);
        motor_output[i]=motor_output_pre[i]/2;
    }
    for(int page=1;page<=2;++page) {
        chassis_vofa_page=page;
        force_control_active=true;
        huart7.gState=HAL_UART_STATE_READY;
        sample(true,true);
        for(int i=0;i<4;++i) {
            near(channel(i),page==1 ? 2.f : 3.f+i);
            near(channel(i+4),page==1 ? 1.f+.1f*i : (3.f+i)/2.f);
        }
        force_control_active=false;
        huart7.gState=HAL_UART_STATE_READY;
        sample(false,false);
        for(int i=0;i<8;++i) near(channel(i),0);
    }
    for (int i=0;i<3;++i) {
        chassis_force.body_target[i]=force_target[i];
        chassis_force.body_force[i]=10.f+i;
        chassis_force.integral[i]=-2.f-i;
    }
    chassis_force.output_scale=.3f;
    chassis_force.yaw_output_scale=.8f;
    for (int page=3;page<=4;++page) {
        chassis_vofa_page=page;
        force_control_active=true;
        huart7.gState=HAL_UART_STATE_READY;
        sample(true,true);
        for(int i=0;i<3;++i) {
            near(channel(i*2),page==3 ? force_target[i] : chassis_force.body_force[i]);
            near(channel(i*2+1),page==3 ? chassis_velocity_feedback[i] : chassis_force.integral[i]);
        }
        near(channel(6),.3f);near(channel(7),.8f);
        force_control_active=false;
        huart7.gState=HAL_UART_STATE_READY;
        sample(false,false);
        for(int i=0;i<8;++i) near(channel(i),0);
    }
}
'''
with tempfile.TemporaryDirectory(prefix="steer-vofa-") as directory:
    cpp=Path(directory)/"test.cpp"
    exe=Path(directory)/"test.exe"
    cpp.write_text(host,encoding="utf-8")
    subprocess.run([*CXX,"-std=c++17","-Wall","-Wextra","-I",ROOT.as_posix(),
                    cpp.as_posix(),(ROOT/"user/core/Alg/Filter/Filter.cpp").as_posix(),"-o",exe.as_posix()],check=True)
    subprocess.run([str(exe)],check=True)
print("PASS: steering calibration, projected wheel speed/current, UART7 framing/busy and feedback loss")
