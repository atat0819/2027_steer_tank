"""Check real six-channel and array VOFA APIs use persistent USB buffers."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")


def function(name):
    match = re.search(r"void " + name + r"\([^;{}]*\)\s*\{", source)
    depth, end = 1, match.end()
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


six = function("vofa_send")
usb = function("vofa_sendN")
assert "get_uart10()" not in six, "VOFA must not transmit onto the servo UART10 bus"
host = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
int critical=0;
#define taskENTER_CRITICAL() (++critical)
#define taskEXIT_CRITICAL() (--critical)
struct USBD_CDC_HandleTypeDef { unsigned TxState=0; } cdc;
enum { USBD_STATE_DEFAULT, USBD_STATE_CONFIGURED };
struct { void *pClassData=nullptr; int dev_state=USBD_STATE_DEFAULT; } hUsbDeviceHS;
uint8_t *active=nullptr;
unsigned sends=0, size=0;
void CDC_Transmit_HS(uint8_t *data,uint16_t length) {
    assert(critical==1); active=data; size=length; ++sends; cdc.TxState=1;
}
void vofa_sendN(const float *,uint8_t);
''' + six + usb + r'''
int main() {
    vofa_send(1,2,3,4,5,6); assert(sends==0 && critical==0);
    hUsbDeviceHS.dev_state=USBD_STATE_CONFIGURED;
    vofa_send(1,2,3,4,5,6); assert(sends==0 && critical==0);
    hUsbDeviceHS.pClassData=&cdc;
    vofa_send(1,2,3,4,5,6); assert(sends==1 && size==28 && critical==0);
    const float first[6]={1,2,3,4,5,6};
    const uint8_t tail[4]={0,0,0x80,0x7F};
    assert(std::memcmp(active,first,sizeof(first))==0);
    assert(std::memcmp(active+sizeof(first),tail,4)==0);
    uint8_t saved[28]; std::memcpy(saved,active,28);
    vofa_send(7,8,9,10,11,12);
    assert(sends==1 && std::memcmp(active,saved,28)==0);
    cdc.TxState=0;
    vofa_send(-1.25f,0,3.5f,-4,5,6);
    const float next[6]={-1.25f,0,3.5f,-4,5,6};
    assert(sends==2 && std::memcmp(active,next,sizeof(next))==0);
    cdc.TxState=0;
    float values[24]; for(unsigned i=0;i<24;++i) values[i]=i-7.25f;
    vofa_sendN(values,24);
    assert(sends==3 && size==100 && std::memcmp(active,values,sizeof(values))==0);
    assert(std::memcmp(active+sizeof(values),tail,4)==0);
    cdc.TxState=0;
    float max_values[30]; for(unsigned i=0;i<30;++i) max_values[i]=i+0.5f;
    vofa_sendN(max_values,30);
    assert(sends==4 && size==124 && std::memcmp(active,max_values,sizeof(max_values))==0);
    assert(std::memcmp(active+sizeof(max_values),tail,4)==0);
    cdc.TxState=0;
    float extended[34]; for(unsigned i=0;i<34;++i) extended[i]=i-15.5f;
    vofa_sendN(extended,34);
    assert(sends==5 && size==140 && std::memcmp(active,extended,sizeof(extended))==0);
    assert(std::memcmp(active+sizeof(extended),tail,4)==0);
    uint8_t saved_extended[140]; std::memcpy(saved_extended,active,140);
    vofa_sendN(values,24);
    assert(sends==5 && std::memcmp(active,saved_extended,140)==0);
    cdc.TxState=0;
    vofa_sendN(nullptr,24);vofa_sendN(values,0);vofa_sendN(values,35);
    assert(sends==5 && critical==0);
}
'''
with tempfile.TemporaryDirectory(prefix="usb_vofa_") as directory:
    cpp = Path(directory) / "test.cpp"
    exe = Path(directory) / "test.exe"
    cpp.write_text(host, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    cpp.as_posix(), "-o", exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: 6/24/30/34-channel USB JustFloat, persistent buffers and busy skip")
