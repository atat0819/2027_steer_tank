"""Run the real HI12 parser and UART7 callbacks, then read the IMU object."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/remote_task.cpp").read_text(encoding="utf-8")
header = (root / "RtosTask/remote_task.hpp").read_text(encoding="utf-8")
assert "hi14." not in source and "HI14.hpp" not in header


def branch(function):
    start = source.index("else if (huart->Instance == UART7)", source.index(function))
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end].replace("else if", "if", 1)


start = source.index("    // ---- 5. UART7")
startup = source[start:source.index("    // ---- 7. USART10", start)]
host = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
struct DMA_HandleTypeDef { bool busy=false; } dma;
struct UART_HandleTypeDef {
    int Instance=7, RxState=0, Lock=0, gState=77;
    DMA_HandleTypeDef *hdmarx=&dma;
} huart7;
DMA_HandleTypeDef &hdma_uart7_rx=dma;
enum { UART7=7, HAL_OK=0, UART_IT_RXNE=1, DMA_IT_HT=1, HAL_UART_RXEVENT_HT=1 };
uint32_t tick=100, valid_updates=0;
int event_type=0, starts=0, aborts=0, ht_disabled=0;
uint32_t HAL_GetTick() { return tick; }
int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *) { return event_type; }
int HAL_UART_AbortReceive(UART_HandleTypeDef *) { ++aborts; dma.busy=false; return HAL_OK; }
#define RESET 0
#define UART_FLAG_ORE 0
#define __HAL_UART_GET_FLAG(h,f) ((void)(h),(void)(f),0)
#define HAL_UARTEx_ReceiveToIdle_DMA(h,d,n) ((void)(h),(void)(d),(void)(n))
#define __HAL_UART_DISABLE_IT(h,f) ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_NEFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_FEFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_PEFLAG(h) ((void)0)
#define __HAL_DMA_DISABLE_IT(h,f) (++ht_disabled)
#include "HI12_imu.hpp"
BSP::IMU::HI12_float imu;
uint8_t imu_rx_buffer[256];
namespace HAL::UART {
struct Data { uint8_t *buffer; uint16_t size; };
struct Device {
    std::function<void(const Data &)> callback;
    UART_HandleTypeDef *get_handle() { return &huart7; }
    void register_rx_callback(std::function<void(const Data &)> fn) { callback=fn; }
    bool receive_dma_idle(const Data &data) {
        assert(data.buffer==imu_rx_buffer && data.size==256);
        if(dma.busy) return false;
        ++starts; dma.busy=true;
        std::memset(data.buffer,0xEE,data.size); // Parsing must use a copied buffer after DMA restart.
        return true;
    }
    void trigger_rx_callbacks(const Data &data) {
        assert(dma.busy && data.buffer != imu_rx_buffer);
        callback(data);
    }
};
struct Bus { Device device; Device &get_uart7() { return device; } } bus;
Bus &get_uart_bus_instance() { return bus; }
}
HAL::UART::Data uart7_rx_data;
'''
state_watch = r'''
#pragma once
#include <cstdint>
extern uint32_t tick,valid_updates;
namespace BSP::WATCH_STATE {
enum class Status { ONLINE,OFFLINE };
struct StateWatch {
    uint32_t last=0, timeout;
    StateWatch(int value):timeout(value) {}
    void UpdateLastTime() { last=tick; ++valid_updates; }
    void UpdateTime() {}
    void CheckStatus() {}
    Status GetStatus() { return tick-last<=timeout ? Status::ONLINE : Status::OFFLINE; }
};
struct BuzzerManagerSimple {
    static BuzzerManagerSimple &getInstance() { static BuzzerManagerSimple b; return b; }
    void requestIMURing() {}
};
}
'''
main = r'''
void feed(const uint8_t *data,uint16_t size) {
    assert(size<=256); std::memcpy(imu_rx_buffer,data,size);
    dma.busy=false; rx(&huart7,size);
}
int main() {
    auto &uart7=HAL::UART::get_uart_bus_instance().get_uart7();
    startup(uart7);
    assert(starts==1 && ht_disabled==1 && valid_updates==0);
    uint8_t frame[82]={0x5A,0xA5,76,0};
    auto put=[&](int offset,float value) { std::memcpy(frame+offset,&value,4); };
    auto seal=[&]() {
        uint16_t crc=0;
        for(unsigned i=0;i<82;++i) {
            if(i==4 || i==5) continue;
            crc^=static_cast<uint16_t>(frame[i])<<8;
            for(unsigned bit=0;bit<8;++bit) crc=(crc&0x8000) ? (crc<<1)^0x1021 : crc<<1;
        }
        frame[4]=crc&255;frame[5]=crc>>8;
    };
    put(54,7.25f);put(58,-8.5f);put(34,-5.25f);seal();
    event_type=HAL_UART_RXEVENT_HT;rx(&huart7,32);
    assert(starts==1 && valid_updates==0);event_type=0;
    feed(frame,64);assert(valid_updates==0);
    feed(frame+64,18);
    assert(imu.GetAngle(1)==-8.5f && imu.GetGyro(1)==-5.25f && imu.GetAngle(0)==7.25f && valid_updates==1);
    tick=120;put(58,-3.25f);seal();
    feed(frame,82);
    assert(imu.GetAngle(1)==-3.25f && valid_updates==2);
    tick=130;frame[4]^=1;
    feed(frame,64);feed(frame+64,18);
    assert(imu.GetAngle(1)==-3.25f && valid_updates==2);seal();
    tick=200;feed(frame,40);error(&huart7);
    assert(imu.GetAngle(1)==-3.25f && aborts==1 && dma.busy && huart7.gState==77);
    feed(frame+40,42);assert(valid_updates==2);
    feed(frame,64);feed(frame+64,18);
    assert(imu.GetAngle(1)==-3.25f && valid_updates==3);
    tick=230;put(58,12.5f);seal();
    uint8_t joined[164];std::memcpy(joined,frame,82);std::memcpy(joined+82,frame,82);
    const auto before=valid_updates;
    feed(joined,64);feed(joined+64,64);feed(joined+128,36);
    assert(imu.GetAngle(1)==12.5f && valid_updates==before+2 && imu.isConnected());
    tick=240;put(58,15.75f);seal();
    std::memcpy(joined,frame,82);std::memcpy(joined+82,frame,82);
    feed(joined,164);
    assert(imu.GetAngle(1)==15.75f && valid_updates==before+4 && imu.isConnected());
    tick=500;assert(!imu.isConnected() && imu.GetAngle(1)==15.75f);
}
'''
with tempfile.TemporaryDirectory(prefix="hi12_uart7_") as directory:
    work = Path(directory)
    for name in ("HI12_imu.hpp", "HI12Base.hpp"):
        text = (root / "user/core/BSP/IMU" / name).read_text(encoding="utf-8")
        text = text.replace("../user/core/BSP/Common/StateWatch/state_watch.hpp", "state_watch.hpp")
        text = text.replace("../user/core/BSP/Common/StateWatch/buzzer_manager.hpp", "state_watch.hpp")
        (work / name).write_text(text, encoding="utf-8")
    (work / "state_watch.hpp").write_text(state_watch, encoding="utf-8")
    test = host
    test += "\nvoid rx(UART_HandleTypeDef *huart,uint16_t Size) {\n" + branch("void HAL_UARTEx_RxEventCallback") + "\n}\n"
    test += "void error(UART_HandleTypeDef *huart) {\n" + branch("void HAL_UART_ErrorCallback") + "\n}\n"
    test += "void startup(HAL::UART::Device &uart7) {\n" + startup + "\n}\n" + main
    (work / "test.cpp").write_text(test, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", ".",
                    "test.cpp", "-o", "test.exe"], cwd=work, check=True)
    subprocess.run([str(work / "test.exe")], check=True)
print("PASS: HI12 UART7 split frames, direct angle/rate reads, CRC rejection and error recovery")
