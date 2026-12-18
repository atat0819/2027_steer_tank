"""Verify VT03 wiring is removed from remote_task and exercise the standalone VT03 parser."""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "RtosTask/remote_task.cpp").read_text(encoding="utf-8")
header = (ROOT / "RtosTask/remote_task.hpp").read_text(encoding="utf-8")
for forbidden in ("VT03.hpp", "imageRemoter", "image_remote_rx_buffer", "hdma_usart1_rx", "get_uart1()", "huart->Instance == USART1"):
    assert forbidden not in source, f"remote_task.cpp must not reference {forbidden}"
    assert forbidden not in header, f"remote_task.hpp must not reference {forbidden}"
project = ET.parse(ROOT / "MDK-ARM/tank_chassis.uvprojx")
assert any(p.text.endswith(r"image_remoter\VT03.cpp") for p in project.findall(".//FilePath"))

HOST = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
uint32_t tick=100, primask=0;
uint32_t HAL_GetTick() { return tick; }
uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask=1; }
void __enable_irq() { primask=0; }
#include "VT03.hpp"
BSP::IMAGE_REMOTER::ImageRemoter imageRemoter(100);
'''
MAIN = r'''
int main() {
    assert(imageRemoter.get_valid_frame_count()==0);
    const uint8_t check[]="123456789";
    assert(imageRemoter.calcCrc16Mcrf4xx(check,9)==0x6F91);
    assert(imageRemoter.calcCrc16CcittFalse(check,9)==0x29B1);
    uint8_t frame[21]={0xA9,0x53};
    auto put=[&](int offset,int length,uint16_t value) {
        for (int bit=0;bit<length;++bit)
            if (value&(1U<<bit)) frame[(offset+bit)/8]|=1U<<((offset+bit)%8);
    };
    put(16,11,1684); put(27,11,364); put(38,11,1200); put(49,11,800);
    put(60,2,2); put(62,1,1); put(63,1,1); put(64,1,1);
    put(65,11,1300); put(76,1,1);
    put(80,16,static_cast<uint16_t>(-123)); put(96,16,456);
    put(112,16,static_cast<uint16_t>(-7)); put(128,2,1); put(130,2,1); put(132,2,1);
    put(136,16,0x8011);
    uint16_t crc=0xFFFF;
    for (int i=0;i<19;++i) {
        crc^=frame[i];
        for (int bit=0;bit<8;++bit) crc=(crc&1) ? (crc>>1)^0x8408 : crc>>1;
    }
    frame[19]=crc&255; frame[20]=crc>>8;
    assert(imageRemoter.parseData(frame,21));
    assert(imageRemoter.get_valid_frame_count()==1 && imageRemoter.isConnected());
    assert(imageRemoter.get_ch0()==1684 && imageRemoter.get_ch1()==364);
    assert(imageRemoter.get_ch2()==1200 && imageRemoter.get_ch3()==800);
    assert(imageRemoter.get_left_stick_x()==-224 && imageRemoter.get_left_stick_y()==176);
    assert(imageRemoter.get_right_x()==1.0f && imageRemoter.get_right_y()==-1.0f);
    assert(imageRemoter.get_scroll()==1300 && imageRemoter.get_mode_sw()==2);
    assert(imageRemoter.get_pause() && imageRemoter.get_fn_l() && imageRemoter.get_fn_r());
    assert(imageRemoter.get_trigger() && imageRemoter.get_mouseMiddle());
    assert(imageRemoter.get_mouseX()==-123 && imageRemoter.get_mouseY()==456);
    assert(imageRemoter.get_mouseZ()==-7 && imageRemoter.get_mouseLeft() && imageRemoter.get_mouseRight());
    assert(imageRemoter.get_keyboard()==0x8011 && imageRemoter.get_key(imageRemoter.KEY_W));
    for (uint16_t split=1;split<21;++split) {
        const auto before=imageRemoter.get_valid_frame_count();
        assert(!imageRemoter.parseData(frame,split));
        assert(imageRemoter.get_valid_frame_count()==before);
        assert(imageRemoter.parseData(frame+split,21-split));
        assert(imageRemoter.get_valid_frame_count()==before+1);
    }
    std::vector<uint8_t> noisy={0x12,0xA9,0x01,0xA9};
    noisy.insert(noisy.end(),frame,frame+21);
    auto before=imageRemoter.get_valid_frame_count();
    assert(imageRemoter.parseData(noisy.data(),noisy.size()));
    assert(imageRemoter.get_valid_frame_count()==before+1);
    uint8_t joined[42]; std::memcpy(joined,frame,21); std::memcpy(joined+21,frame,21);
    int32_t x=0,y=0; imageRemoter.ConsumeMouseDelta(x,y);
    assert(imageRemoter.parseData(joined,42));
    imageRemoter.ConsumeMouseDelta(x,y);
    assert(x==-246 && y==912 && primask==0);
    primask=1; imageRemoter.ConsumeMouseDelta(x,y);
    assert(x==0 && y==0 && primask==1); primask=0;
    before=imageRemoter.get_valid_frame_count();
    const auto errors=imageRemoter.get_crc_error_count();
    uint8_t bad[21]; std::memcpy(bad,frame,21); bad[20]^=1;
    tick=250;
    assert(!imageRemoter.parseData(bad,21));
    assert(imageRemoter.get_valid_frame_count()==before && imageRemoter.get_crc_error_count()==errors+1);
    assert(imageRemoter.get_mouseX()==-123 && !imageRemoter.isConnected());
    assert(!imageRemoter.parseData(frame,10));
    imageRemoter.resetReceiveBuffer();
    assert(!imageRemoter.parseData(frame+10,11));
    assert(imageRemoter.get_valid_frame_count()==before);
    assert(imageRemoter.parseData(frame,21));
    assert(imageRemoter.get_valid_frame_count()==before+1 && imageRemoter.isConnected());
}
'''

with tempfile.TemporaryDirectory(prefix="vt03_parser_") as directory:
    work = Path(directory)
    for name in ("VT03.hpp", "VT03.cpp"):
        text = (ROOT / "user/core/BSP/image_remoter" / name).read_text(encoding="utf-8")
        text = text.replace("../user/core/BSP/Common/StateWatch/state_watch.hpp", "state_watch.hpp")
        text = text.replace("../user/core/BSP/Common/StateWatch/buzzer_manager.hpp", "buzzer_manager.hpp")
        (work / name).write_text(text, encoding="utf-8")
    for name in ("state_watch.hpp", "state_watch.cpp"):
        text = (ROOT / "user/core/BSP/Common/StateWatch" / name).read_text(encoding="utf-8")
        (work / name).write_text(text, encoding="utf-8")
    (work / "main.h").write_text(
        "#pragma once\n#include <cstdint>\nuint32_t HAL_GetTick();\n"
        "uint32_t __get_PRIMASK();\nvoid __disable_irq();\nvoid __enable_irq();\n", encoding="utf-8")
    (work / "buzzer_manager.hpp").write_text(
        "#pragma once\nnamespace BSP::WATCH_STATE { struct BuzzerManagerSimple {\n"
        "static BuzzerManagerSimple &getInstance() { static BuzzerManagerSimple b; return b; }\n"
        "void requestRemoteRing() {} }; }\n", encoding="utf-8")
    (work / "test.cpp").write_text(HOST + MAIN, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I.",
                    "VT03.cpp", "state_watch.cpp", "test.cpp", "-o", "test.exe"], cwd=work, check=True)
    subprocess.run([str(work / "test.exe")], check=True)
print("PASS: remote_task VT03 wiring removed and standalone VT03 parser passed")
