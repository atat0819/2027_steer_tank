"""Execute actual steering VOFA telemetry capture/publication and USB JustFloat transport."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]
source=(ROOT/"RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
code=re.sub(r"/\*.*?\*/|//[^\n]*","",source,flags=re.S)
assert "vofa_sendN(steer_vofa_channels, 6);" in code, "6-channel steering USB telemetry is missing"
assert "power_channels" not in source, "retired power-meter telemetry must be removed"

def function(anchor):
    start=source.index(anchor)
    pos=source.index("{",start)+1
    end,depth=pos,1
    while depth:
        depth+=(source[end]=="{")-(source[end]=="}")
        end+=1
    return source[start:end]

usb=function("void vofa_sendN(const float *data, uint8_t count)")
start=source.index("// 舵向 VOFA：")
publish=source[start:source.index("// 更新待发送的裁判数据",start)]
# Publication must remain in the common loop, outside drive-enable/STOP branches.
prefix=re.sub(r"/\*.*?\*/|//[^\n]*","",source[:start],flags=re.S)
assert prefix.count("{")-prefix.count("}")==2
assert "steer_vofa_channels[" not in prefix, "all channel assignments belong in the send block"
assert "last_force_vofa_tick" not in code, "send once per task iteration"
assert "power_meter" not in publish and "PowerData" not in publish, \
    "steer stream must not depend on power-meter frames"

host=r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
float steer_angle[4]={},steer_target[4]={},steer_speed[4]={},steer_speed_target[4]={},steer_current_output[4]={};
int critical=0;
#define taskENTER_CRITICAL() (++critical)
#define taskEXIT_CRITICAL() (--critical)
struct USBD_CDC_HandleTypeDef { unsigned TxState=0; } cdc;
enum { USBD_STATE_DEFAULT,USBD_STATE_CONFIGURED };
struct { void *pClassData=nullptr;int dev_state=USBD_STATE_DEFAULT; } hUsbDeviceHS;
uint8_t *active=nullptr;
unsigned sends=0,length=0;
void CDC_Transmit_HS(uint8_t *data,uint16_t size) {
    assert(critical==1);active=data;length=size;++sends;cdc.TxState=1;
}
'''+usb+r'''
void sample(bool force_control_active,bool wheel_feedback_valid,float delta=0) {
    if(force_control_active) {
        steer_target[0]=.75f+delta;
        steer_speed_target[0]=1.5f;
        steer_current_output[0]=1.2f;
    } else {
        std::memcpy(steer_target,steer_angle,sizeof(steer_target));
        std::memset(steer_speed_target,0,sizeof(steer_speed_target));
        std::memset(steer_current_output,0,sizeof(steer_current_output));
    }
'''+publish+r'''
    assert(critical==0);
}
float channel(unsigned index) {
    float value;std::memcpy(&value,active+index*sizeof(float),sizeof(value));return value;
}
void near(float actual,float expected) {
    assert(std::isfinite(actual)&&std::fabs(actual-expected)<.0001f);
}
int main() {
    sample(true,true);assert(sends==0); // USB unconfigured.
    hUsbDeviceHS.dev_state=USBD_STATE_CONFIGURED;
    sample(true,true);assert(sends==0); // No CDC class instance.
    hUsbDeviceHS.pClassData=&cdc;
    steer_angle[0]=.25f;steer_speed[0]=.8f;
    sample(true,true);assert(sends==1&&length==28);
    const float expected[6]={.75f,.25f,.50f,1.5f,.8f,1.2f};
    for(unsigned i=0;i<6;++i) near(channel(i),expected[i]);
    const uint8_t tail[4]={0,0,0x80,0x7f};assert(std::memcmp(active+24,tail,4)==0);
    uint8_t saved[28];std::memcpy(saved,active,28);
    sample(true,true,1.0f);assert(sends==1&&std::memcmp(active,saved,28)==0);
    cdc.TxState=0;
    sample(true,true,1.0f);assert(sends==2);near(channel(0),1.75f);near(channel(2),1.50f);
    cdc.TxState=0;
    steer_angle[0]=-.40f;steer_speed[0]=.3f;
    sample(false,true);assert(sends==3); // STOP keeps genuine steer feedback.
    near(channel(0),-.40f);near(channel(1),-.40f);near(channel(2),0);
    near(channel(3),0);near(channel(4),.3f);near(channel(5),0);
    cdc.TxState=0;sample(false,false);assert(sends==4); // Invalid feedback zeroes all steer telemetry.
    for(unsigned i=0;i<6;++i) near(channel(i),0);
    cdc.TxState=0;sample(true,true);assert(sends==5);near(channel(0),.75f);
    cdc.TxState=0;
    const float too_many[32]={};
    vofa_sendN(nullptr,6);vofa_sendN(expected,0);vofa_sendN(too_many,32);
    assert(sends==5&&critical==0);
}
'''
with tempfile.TemporaryDirectory(prefix="steer-vofa-") as directory:
    cpp=Path(directory)/"test.cpp"
    exe=Path(directory)/"test.exe"
    cpp.write_text(host,encoding="utf-8")
    subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-I",ROOT.as_posix(),
                    cpp.as_posix(),"-o",exe.as_posix()],check=True)
    subprocess.run([str(exe)],check=True)
print("PASS: 6 steering VOFA channels for ID 1, USB framing/busy and STOP/fault/recovery")
