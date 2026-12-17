"""Exercise the real chassis/gimbal RS485 code with fake UART and DBUS devices.

Run with CXX set to a working host C++ compiler, or use g++ from PATH.
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
hal = r'''
#pragma once
#include <stdint.h>
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
struct UART_HandleTypeDef { unsigned gState = HAL_UART_STATE_READY; };
extern uint32_t now;
inline uint32_t HAL_GetTick() { return now; }
'''
uart = r'''
#pragma once
#include "stm32h7xx_hal.h"
namespace HAL { namespace UART {
struct Data { uint8_t *buffer; uint16_t size; };
extern unsigned board, attempts[2];
extern bool accept[2];
extern UART_HandleTypeDef handles[2];
extern uint8_t *active[2];
extern uint16_t lengths[2];
struct Device {
    unsigned id;
    UART_HandleTypeDef *get_handle() { return &handles[id]; }
    bool transmit_dma(const Data &data) {
        ++attempts[id];
        if (!accept[id]) return false;
        active[id] = data.buffer;
        lengths[id] = data.size;
        handles[id].gState = HAL_UART_STATE_BUSY_TX;
        return true;
    }
};
struct Bus {
    Device devices[2] = {{0}, {1}};
    Device &get_uart3() { return devices[board]; }
};
inline Bus &get_uart_bus_instance() { static Bus bus; return bus; }
} }
'''
remote = r'''
#pragma once
#include <stdint.h>
#include <string.h>
struct RemoteStub {
    unsigned parsed = 0;
    int32_t mouse_x = 0;
    uint8_t raw[18] = {};
    void parseData(const uint8_t *data) {
        memcpy(raw, data, sizeof(raw));
        ++parsed;
        mouse_x += static_cast<int16_t>(data[6] | (data[7] << 8));
    }
    uint8_t get_s1() const { return (raw[5] >> 6) & 3U; }
    uint8_t get_s2() const { return (raw[5] >> 4) & 3U; }
};
extern RemoteStub remoteController;
'''
checks = r'''
#include <cassert>
#include <cmath>
#include <cstring>
#include "rs485_protocol.hpp"
#include "chassis/communication/boards_communication_uart_485.hpp"
#include "gimbal/communication_between_boards/boards_communication_uart_485.hpp"
#include "uart_stub.hpp"
#include "remote_stub.hpp"
#include "usb_device.h"
#include "chassis/communication/vision_usb.h"
#include "gimbal/communication_between_boards/vision_target.hpp"
#include "gimbal/communication_between_boards/input_dispatcher.hpp"
uint32_t now = 100;
RemoteStub remoteController;
namespace HAL { namespace UART {
unsigned board = 0, attempts[2] = {};
bool accept[2] = {true, true};
UART_HandleTypeDef handles[2];
uint8_t *active[2] = {};
uint16_t lengths[2] = {};
} }
volatile bool chassis_gyro_active = false;
USBD_CDC_HandleTypeDef cdc{};
extern "C" { USBD_HandleTypeDef hUsbDeviceHS = {&cdc, USBD_STATE_CONFIGURED}; }
unsigned usb_calls = 0;
uint8_t usb_sent[36] = {};
uint8_t *usb_active = nullptr;
extern "C" uint8_t CDC_Transmit_HS(uint8_t *data, uint16_t size) {
    assert(size == 36); ++usb_calls; usb_active=data;
    memcpy(usb_sent,data,size); cdc.TxState=1; return USBD_OK;
}
float floatAt(const uint8_t *data) { float value; memcpy(&value,data,4); return value; }
void sendReady() {
    HAL::UART::board=0;
    HAL::UART::handles[0].gState=HAL_UART_STATE_READY;
    Chassis485_Send();
    assert(HAL::UART::lengths[0]==BoardLink::kChassisSize);
}
int main() {
    using namespace HAL::UART;
    assert(BoardLink::crc16(reinterpret_cast<const uint8_t*>("123456789"),9)==0x6f91);
    uint8_t dbus[18] = {};
    const unsigned channels[4] = {364, 1684, 700, 1400};
    // Independently pack the four 11-bit DBUS channels for the input fixture.
    for (unsigned channel=0; channel<4; ++channel)
        for (unsigned bit=0; bit<11; ++bit)
            dbus[(channel*11+bit)/8] |= ((channels[channel]>>bit)&1U)<<((channel*11+bit)%8);
    dbus[5] |= (3U<<6)|(1U<<4);
    BoardLink::put16(dbus+6,static_cast<uint16_t>(-123));
    BoardLink::put16(dbus+8,32767);
    BoardLink::put16(dbus+10,static_cast<uint16_t>(-45));
    dbus[12]=1; dbus[13]=0;
    BoardLink::put16(dbus+14,0xa55a);
    BoardLink::put16(dbus+16,1684);
    assert(BoardLink::dbusValid(dbus));

    Chassis485_UpdateRemote(dbus);
    Chassis485_UpdateReferee(0x1234,0x4567,0x1111,1,1);
    // Input DMA may overwrite its buffer after the callback; the saved frame must survive.
    uint8_t expected[18]; memcpy(expected,dbus,18); memset(dbus,0,18);
    sendReady();
    uint8_t frame[BoardLink::kChassisSize]; memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(frame[0]==0x91 && frame[1]==0x78 && memcmp(frame+2,expected,18)==0);
    BoardLink::ChassisData decoded{};
    assert(BoardLink::decodeChassis(frame,decoded));
    assert(decoded.remote_online && decoded.remote_sequence==1 && decoded.cooling==0x1234);
    assert(decoded.heat_limit==0x4567 && decoded.heat_42mm==0x1111 && decoded.referee_online);

    board=1;
    BoardLink::GimbalData feedback{};
    feedback.mode=1; feedback.valid_flags=BoardLink::kFeedbackAllValid;
    feedback.q[0]=1; feedback.yaw_encoder=0.1f; feedback.pitch_encoder=-0.2f;
    Gimbal485_UpdateFeedback(feedback);
    const uint8_t noise[]={1,0x91,2,0x78,0};
    Gimbal485_Parse(noise,sizeof(noise));
    Gimbal485_Parse(frame,11); assert(remoteController.parsed==0);
    Gimbal485_Parse(frame+11,BoardLink::kChassisSize-11);
    assert(remoteController.parsed==1 && remoteController.mouse_x==-123);
    assert(memcmp(remoteController.raw,expected,18)==0 && Gimbal485_RemoteOnline());
    Gimbal485RefereeData referee; Gimbal485_GetRefereeData(referee);
    assert(referee.received && referee.cooling_value==0x1234 && referee.age_ms==0);
    uint8_t reply[BoardLink::kGimbalSize];
    assert(lengths[1]==sizeof(reply)); memcpy(reply,active[1],sizeof(reply));
    board=0; Chassis485_Parse(reply,3); ChassisVision_SendUsb(); assert(usb_calls==0);
    Chassis485_Parse(reply+3,sizeof(reply)-3);
    hUsbDeviceHS.pClassData=nullptr; ChassisVision_SendUsb(); assert(usb_calls==0);
    hUsbDeviceHS.pClassData=&cdc; hUsbDeviceHS.dev_state=0;
    ChassisVision_SendUsb(); assert(usb_calls==0);
    hUsbDeviceHS.dev_state=USBD_STATE_CONFIGURED; ChassisVision_SendUsb();
    assert(usb_calls==1 && usb_sent[2]==1 && usb_sent[3]==2);
    assert(floatAt(usb_sent+20)==0.1f && floatAt(usb_sent+24)==-0.2f);
    assert(floatAt(usb_sent+28)==16.2f && BoardLink::get16(usb_sent+32)==0);
    assert(BoardLink::get16(usb_sent+34)==BoardLink::crc16(usb_sent,34));

    // Same DBUS sequence: update referee data and replies, but consume no mouse delta twice.
    decoded.cooling=200;
    BoardLink::encodeChassis(frame,decoded);
    board=1;
    uint8_t pair[2*BoardLink::kChassisSize]; memcpy(pair,frame,BoardLink::kChassisSize); memcpy(pair+BoardLink::kChassisSize,frame,BoardLink::kChassisSize);
    Gimbal485_Parse(pair,sizeof(pair));
    assert(remoteController.parsed==1 && remoteController.mouse_x==-123);
    Gimbal485_GetRefereeData(referee); assert(referee.cooling_value==200);

    // Identical input bytes from a NEW radio frame must be parsed once more.
    now+=7; board=0; Chassis485_UpdateRemote(expected); sendReady();
    memcpy(frame,active[0],BoardLink::kChassisSize); board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==2 && remoteController.mouse_x==-246);
    // CRC failure must not publish input; the next valid frame must resynchronize.
    now+=7; board=0; Chassis485_UpdateRemote(expected); sendReady();
    memcpy(frame,active[0],BoardLink::kChassisSize); frame[8]^=1; board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==2);
    frame[8]^=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); assert(remoteController.parsed==3);

    // Busy DMA cannot have its active transmission buffer overwritten.
    board=0; uint8_t saved[BoardLink::kChassisSize]; memcpy(saved,active[0],BoardLink::kChassisSize);
    now+=7; Chassis485_UpdateRemote(expected);
    const unsigned attempts_before=attempts[0]; Chassis485_Send();
    assert(attempts[0]==attempts_before && memcmp(saved,active[0],BoardLink::kChassisSize)==0);
    handles[0].gState=HAL_UART_STATE_READY; accept[0]=false; Chassis485_Send();
    accept[0]=true; Chassis485_Send();
    memcpy(frame,active[0],BoardLink::kChassisSize); board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==4);

    // A valid CRC cannot turn invalid DBUS switches into a valid radio sample.
    assert(BoardLink::decodeChassis(frame,decoded));
    decoded.dbus[5]&=0x0f; BoardLink::encodeChassis(frame,decoded);
    now+=5; Gimbal485_Parse(frame,BoardLink::kChassisSize); assert(remoteController.parsed==4);
    Gimbal485_GetRefereeData(referee); assert(referee.age_ms==5);
    memcpy(decoded.dbus,expected,18);
    // Explicit radio offline and recovery, even with the same sequence.
    decoded.remote_online=0; BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(!Gimbal485_RemoteOnline());
    decoded.remote_online=1; BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(Gimbal485_RemoteOnline() && remoteController.parsed==5);
    // A link timeout followed by recovery may accept a reused sequence.
    now+=100; assert(!Gimbal485_RemoteOnline()); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==6);

    // Sequence wrap must still recognize a new radio frame.
    decoded.remote_sequence=65535; BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    decoded.remote_sequence=0; BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==8);
    // The chassis must mark its cached radio frame offline after 100 ms.
    sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize); assert(BoardLink::decodeChassis(frame,decoded));
    assert(!decoded.remote_online);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); assert(!Gimbal485_RemoteOnline());

    // An old camera sample and repeated heartbeats cannot refresh USB feedback.
    handles[1].gState=HAL_UART_STATE_READY; Gimbal485_Send(); memcpy(reply,active[1],sizeof(reply));
    BoardLink::GimbalData stale{}; assert(BoardLink::decodeGimbal(reply,stale));
    assert(stale.valid_flags==0 && stale.mode==0);
    board=0; Chassis485_Parse(reply,sizeof(reply)); cdc.TxState=0;
    ChassisVision_SendUsb(); assert(usb_calls==1);
    // Fresh radio data and the unsigned time checks also work across tick wrap.
    now=0xfffffff0U; Chassis485_UpdateRemote(expected); sendReady();
    now=0x20U; sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.remote_online);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); assert(Gimbal485_RemoteOnline());

    // Two accepted radio frames before the next send must both reach the gimbal.
    now=1000;
    uint8_t pressed[18], released[18];
    memcpy(pressed,expected,18); memcpy(released,expected,18);
    BoardLink::put16(pressed+6,11); BoardLink::put16(pressed+14,1U<<8);
    BoardLink::put16(released+6,static_cast<uint16_t>(-7)); BoardLink::put16(released+14,0);
    Chassis485_UpdateRemote(pressed); Chassis485_UpdateRemote(released);
    const unsigned burst_before=remoteController.parsed;
    const int32_t mouse_before=remoteController.mouse_x;
    sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(memcmp(frame+2,pressed,18)==0);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    now+=2; sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(memcmp(frame+2,released,18)==0);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(remoteController.parsed==burst_before+2);
    assert(remoteController.mouse_x==mouse_before+4);

    // Only frames routed to camera Yaw contribute X, at most once per sequence.
    now+=2;
    pressed[5] = (pressed[5] & 0x0fU) | 0xf0U;
    pressed[13] = 1;
    Chassis485_UpdateRemote(pressed);
    sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.yaw_mouse_active);
    assert((frame[20]&0x03U)==0x03U);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); Gimbal485_Parse(frame,BoardLink::kChassisSize);
    auto camera=Gimbal485_ConsumeYawMouseInput();
    assert(camera.online && remoteController.get_s1()==3 && remoteController.get_s2()==3);
    assert(camera.mouse_active && camera.mouse_delta_x==11);
    assert(Gimbal485_ConsumeYawMouseInput().mouse_delta_x==0);

    // Ownership can change independently of the DBUS sequence. Drop pending Yaw X
    // on gyro entry; resume on exit without replaying an already consumed delta.
    now+=2; Chassis485_UpdateRemote(pressed); sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    const unsigned parsed_before_gyro=remoteController.parsed;
    chassis_gyro_active=true;
    now+=2; sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(BoardLink::decodeChassis(frame,decoded) && !decoded.yaw_mouse_active);
    assert(decoded.dbus[13]==1); // Keep RMB and all raw input intact for Pitch/other consumers.
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    camera=Gimbal485_ConsumeYawMouseInput();
    assert(camera.online && !camera.mouse_active && camera.mouse_delta_x==0);
    assert(remoteController.parsed==parsed_before_gyro);
    now+=2; Chassis485_UpdateRemote(pressed); sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    camera=Gimbal485_ConsumeYawMouseInput();
    assert(!camera.mouse_active && camera.mouse_delta_x==0);
    chassis_gyro_active=false;
    now+=2; sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.yaw_mouse_active);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    camera=Gimbal485_ConsumeYawMouseInput();
    assert(camera.mouse_active && camera.reanchor && camera.mouse_delta_x==0);
    assert(remoteController.parsed==parsed_before_gyro+1);
    now+=2; Chassis485_UpdateRemote(pressed); sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    assert(Gimbal485_ConsumeYawMouseInput().mouse_delta_x==11);

    // A release clears pending X from a preceding pressed sample.
    now+=2; Chassis485_UpdateRemote(pressed); sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    now+=2; released[5]=pressed[5];
    Chassis485_UpdateRemote(released); sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize);
    camera=Gimbal485_ConsumeYawMouseInput();
    assert(camera.online && remoteController.get_s1()==3 && remoteController.get_s2()==3);
    assert(!camera.mouse_active && camera.mouse_delta_x==0);
    const unsigned parsed_before_timeout=remoteController.parsed;

    // Repeated heartbeats with a frozen radio sequence cannot keep input online forever.
    for (unsigned i=0;i<5;++i) { now+=20; Gimbal485_Parse(frame,BoardLink::kChassisSize); }
    assert(!Gimbal485_RemoteOnline() && remoteController.parsed==parsed_before_timeout);
    camera=Gimbal485_ConsumeYawMouseInput();
    assert(!camera.online && !camera.mouse_active && camera.mouse_delta_x==0);

    // A fresh radio sample must not cause queued commands older than 100 ms to replay.
    now=1200; Chassis485_UpdateRemote(pressed);
    now=1301; Chassis485_UpdateRemote(released);
    sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
    assert(memcmp(frame+2,released,18)==0);
    board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); assert(Gimbal485_RemoteOnline());

    // Bounded queue overflow explicitly keeps the newest eight frames, in order.
    now=1400;
    uint8_t burst[18]; memcpy(burst,expected,18);
    for (unsigned i=1;i<=10;++i) { BoardLink::put16(burst+6,i); Chassis485_UpdateRemote(burst); }
    for (unsigned i=3;i<=10;++i) {
        sendReady(); memcpy(frame,active[0],BoardLink::kChassisSize);
        assert(BoardLink::get16(frame+8)==i);
        board=1; Gimbal485_Parse(frame,BoardLink::kChassisSize); now+=2;
    }

    // The actual key dispatcher clears latched R/V and mouse state on the offline input.
    now=2000; input_dispatcher.Update(3,3,0,false,false);
    now+=31; input_dispatcher.Update(3,3,(1U<<8)|(1U<<14),true,false);
    now+=31; input_dispatcher.Update(3,3,(1U<<8)|(1U<<14),true,false);
    assert(input_dispatcher.IsFrictionOn() && input_dispatcher.IsHeatLimitBypassed());
    assert(input_dispatcher.IsLeftButtonPressed());
    input_dispatcher.Update(0,0,0,false,false);
    assert(!input_dispatcher.IsFrictionOn() && !input_dispatcher.IsHeatLimitBypassed());
    assert(!input_dispatcher.IsLeftButtonPressed());

    assert(fabsf(BoardLink::yawOffsetDeg(24))<0.001f);
    assert(BoardLink::yawOffsetDeg(204)==-180.0f);

    // All switch combinations reach the control task as raw decoded switches.
    assert(BoardLink::decodeChassis(frame,decoded));
    board=1;
    for (uint8_t s1=1; s1<=3; ++s1) {
        for (uint8_t s2=1; s2<=3; ++s2) {
            ++now;
            ++decoded.remote_sequence;
            decoded.dbus[5]=(decoded.dbus[5]&0x0fU)|(s1<<6)|(s2<<4);
            BoardLink::encodeChassis(frame,decoded);
            Gimbal485_Parse(frame,BoardLink::kChassisSize);
            camera=Gimbal485_ConsumeYawMouseInput();
            assert(camera.online && remoteController.get_s1()==s1 && remoteController.get_s2()==s2);
        }
    }

    // USB target fragments -> chassis frame -> real gimbal vision parser.
    now=2500; board=0;
    uint8_t target[BoardLink::kVisionSize]={'S','P',2,0};
    const float targets[]={0.7f,0.1f,0.2f,-0.4f,-0.1f,-0.2f};
    for(unsigned i=0;i<6;++i) memcpy(target+4+i*4,targets+i,4);
    BoardLink::put16(target+28,BoardLink::crc16(target,28));
    ChassisVision_ParseUsb(target,10);
    Chassis485_UpdateRemote(pressed); sendReady(); memcpy(frame,active[0],sizeof(frame));
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.vision_age_ms==UINT16_MAX);
    ChassisVision_ParseUsb(target+10,20);
    now+=40; sendReady(); memcpy(frame,active[0],sizeof(frame));
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.vision_age_ms==40);
    assert(memcmp(decoded.vision,target,sizeof(target))==0);
    board=1; Gimbal485_Parse(frame,sizeof(frame));
    assert(vision_target.IsVisionReady() && vision_target.IsDataFresh());
    assert(vision_target.GetMode()==2 && vision_target.GetYawAngle()==0.7f);
    assert(vision_target.GetPitchVelocity()==-0.1f && vision_target.GetYawAcceleration()==0.2f);
    now+=59; Gimbal485_Parse(frame,sizeof(frame)); assert(vision_target.IsDataFresh());
    ++now; Gimbal485_Parse(frame,sizeof(frame)); assert(!vision_target.IsDataFresh());

    // Valid outer CRC cannot make an invalid inner SP frame a new target.
    ++decoded.vision_sequence; decoded.vision_age_ms=0; decoded.vision[4]^=1;
    BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,sizeof(frame));
    assert(!vision_target.IsDataFresh());
    decoded.vision[4]^=1;
    decoded.vision[2]=0;
    BoardLink::put16(decoded.vision+28,BoardLink::crc16(decoded.vision,28));
    BoardLink::encodeChassis(frame,decoded); Gimbal485_Parse(frame,sizeof(frame));
    assert(vision_target.GetMode()==0 && vision_target.IsDataFresh() && !vision_target.IsVisionReady());

    // Corrupt USB packets do not advance the target sequence; concatenated valid ones do.
    board=0; target[4]^=1; ChassisVision_ParseUsb(target,sizeof(target));
    now+=2; sendReady(); memcpy(frame,active[0],sizeof(frame));
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.vision_sequence==1);
    target[4]^=1;
    uint8_t usb_pair[61]={0xff}; memcpy(usb_pair+1,target,30); memcpy(usb_pair+31,target,30);
    ChassisVision_ParseUsb(usb_pair,sizeof(usb_pair));
    now+=2; sendReady(); memcpy(frame,active[0],sizeof(frame));
    assert(BoardLink::decodeChassis(frame,decoded) && decoded.vision_sequence==3);
    now+=100; sendReady(); memcpy(frame,active[0],sizeof(frame));
    board=1; Gimbal485_Parse(frame,sizeof(frame)); assert(!vision_target.IsDataFresh());

    // Updated camera feedback cannot overwrite a pending USB transfer.
    now=4000; board=1; Gimbal485_UpdateFeedback(feedback);
    handles[1].gState=HAL_UART_STATE_READY; Gimbal485_Send(); memcpy(reply,active[1],sizeof(reply));
    board=0; Chassis485_Parse(reply,sizeof(reply)); cdc.TxState=0; ChassisVision_SendUsb();
    const unsigned delivered=usb_calls;
    uint8_t in_flight[36]; memcpy(in_flight,usb_active,36);
    feedback.yaw_encoder=0.3f;
    now+=2; board=1; Gimbal485_UpdateFeedback(feedback);
    handles[1].gState=HAL_UART_STATE_READY; Gimbal485_Send(); memcpy(reply,active[1],sizeof(reply));
    board=0; Chassis485_Parse(reply,sizeof(reply)); ChassisVision_SendUsb();
    assert(usb_calls==delivered && memcmp(in_flight,usb_active,36)==0);
    cdc.TxState=0; ChassisVision_SendUsb();
    assert(usb_calls==delivered+1 && floatAt(usb_sent+20)==0.3f);
    Chassis485_Parse(reply,sizeof(reply)); cdc.TxState=0; ChassisVision_SendUsb();
    assert(usb_calls==delivered+1); // Repeated sampling sequence is not new data.

    // Both transfer queues contribute to the feedback's age, and bad CRC is rejected.
    now=5000; board=1; Gimbal485_UpdateFeedback(feedback);
    now+=90; handles[1].gState=HAL_UART_STATE_READY; Gimbal485_Send(); memcpy(reply,active[1],sizeof(reply));
    board=0; reply[24]^=1; Chassis485_Parse(reply,sizeof(reply));
    ChassisVision_SendUsb(); assert(usb_calls==delivered+1);
    reply[24]^=1; Chassis485_Parse(reply,sizeof(reply));
    now+=10; ChassisVision_SendUsb(); assert(usb_calls==delivered+1);
    now+=1; Chassis485_Parse(reply,sizeof(reply)); ChassisVision_SendUsb();
    assert(usb_calls==delivered+1); // A duplicate cannot revive the expired sample.

    now+=1; board=1; feedback.valid_flags=BoardLink::kImuValid;
    Gimbal485_UpdateFeedback(feedback); handles[1].gState=HAL_UART_STATE_READY;
    Gimbal485_Send(); memcpy(reply,active[1],sizeof(reply));
    board=0; Chassis485_Parse(reply,sizeof(reply)); ChassisVision_SendUsb();
    assert(usb_calls==delivered+1); // The SP packet has no validity flags: don't send invalid angles.
}
'''

with tempfile.TemporaryDirectory(prefix="raw_dbus_485_", ignore_cleanup_errors=True) as directory:
    work = Path(directory)
    def put(name, text):
        p=work/name; p.parent.mkdir(parents=True,exist_ok=True); p.write_text(text,encoding="utf-8")
    shutil.copyfile(root/"rs485_protocol.hpp",work/"rs485_protocol.hpp")
    for board, source, fixture in (
        ("chassis","steer_tank_chassis","communication"),
        ("gimbal","steer_tank_gimbal","communication_between_boards"),
    ):
        for ext in ("cpp","hpp"):
            target=work/board/fixture/f"boards_communication_uart_485.{ext}"
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(root/source/fixture/target.name,target)
        put(f"{board}/user/core/HAL/UART/uart_hal.hpp",'#include "uart_stub.hpp"\n')
    put("chassis/RtosTask/can_send_task.hpp", "#pragma once\nextern volatile bool chassis_gyro_active;\n")
    put("gimbal/RtosTask/remote_control_task.hpp",'#include "remote_stub.hpp"\n')
    for ext in ("cpp", "hpp"):
        shutil.copyfile(root/"steer_tank_gimbal/communication_between_boards"/f"input_dispatcher.{ext}",
                        work/"gimbal/communication_between_boards"/f"input_dispatcher.{ext}")
    put("gimbal/user/core/BSP/RemoteControl/DT7.hpp", """#pragma once
namespace BSP { namespace REMOTE_CONTROL {
struct RemoteController { enum { DOWN=2, MIDDLE=3, KEY_R=1U<<8, KEY_V=1U<<14 }; };
} }
""")
    shutil.copyfile(root/"steer_tank_chassis/communication/vision_usb.h",work/"chassis/communication/vision_usb.h")
    for ext in ("cpp", "hpp"):
        shutil.copyfile(root/"steer_tank_gimbal/communication_between_boards"/f"vision_target.{ext}",
                        work/"gimbal/communication_between_boards"/f"vision_target.{ext}")
        target=work/"chassis/communication/vision"/f"vision_communication.{ext}"
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(root/"steer_tank_chassis/communication/vision"/target.name,target)
    put("usb_device.h", """#pragma once
#include <stdint.h>
enum { USBD_STATE_CONFIGURED=1, USBD_OK=0 };
struct USBD_CDC_HandleTypeDef { uint32_t TxState=0; };
struct USBD_HandleTypeDef { void *pClassData; uint8_t dev_state; };
extern "C" USBD_HandleTypeDef hUsbDeviceHS;
""")
    put("usbd_cdc_if.h", '#include "usb_device.h"\nextern "C" uint8_t CDC_Transmit_HS(uint8_t*,uint16_t);\n')
    put("main.h", '#include "stm32h7xx_hal.h"\n')
    put("stm32h7xx_hal.h",hal)
    put("uart_stub.hpp",uart)
    put("remote_stub.hpp",remote)
    put("FreeRTOS.h","#pragma once\n")
    put("task.h","#pragma once\n#define taskENTER_CRITICAL() ((void)0)\n#define taskEXIT_CRITICAL() ((void)0)\n")
    put("test.cpp",checks)
    compiler=os.environ.get("CXX","g++")
    command=[compiler,"-std=c++11","-I.","test.cpp",
             "chassis/communication/boards_communication_uart_485.cpp",
             "gimbal/communication_between_boards/boards_communication_uart_485.cpp",
             "gimbal/communication_between_boards/input_dispatcher.cpp",
             "gimbal/communication_between_boards/vision_target.cpp",
             "chassis/communication/vision/vision_communication.cpp",
             "-o","test.exe"]
    prefix=os.environ.get("CXX_TOOL_PREFIX")
    if prefix:
        command.insert(1, "-B" + prefix + os.sep)
    if os.name == "nt":
        import ctypes
        ctypes.windll.kernel32.SetErrorMode(0x8003)
        command.insert(1, "-static")
    subprocess.run(command,cwd=work,check=True,timeout=45)
    subprocess.run([str(work/"test.exe")],check=True,timeout=10)
print("PASS: DBUS/ownership/queue regressions, USB-SP-RS485 targets, camera feedback, CRC/fragments, busy buffers and stale sequence/age guards")
