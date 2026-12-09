"""Exercise the actual UART10 startup/RX/error paths and servo parser."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
remote = (root / "RtosTask/remote_task.cpp").read_text(encoding="utf-8")
active = re.sub(r"//[^\n]*|/\*.*?\*/", "", remote, flags=re.S)
assert "chassis_to_arm.SendRemoteData(" not in active
assert "PowerData = sample" not in active
assert "PowerData_t" not in (root / "RtosTask/remote_task.hpp").read_text(encoding="utf-8")
assert "get_uart10()" not in (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
task = (root / "RtosTask/transfer_image_task.cpp").read_text(encoding="utf-8")
assert "get_uart10(), 1" in task and "GetControlInputSnapshot()" in task
rtos = (root / "Core/Src/freertos.c").read_text(encoding="utf-8")
assert "xTaskCreate(transfer_image_task," in rtos
assert "start_transfer_image != pdPASS" in rtos
project_path = root / "MDK-ARM/tank_chassis.uvprojx"
project = ET.parse(project_path).getroot()
assert all("chassis_to_arm" not in f.findtext("FileName", "") for f in project.iter("File"))
for name in ("FashionStarServo.cpp", "FashionStarServo.hpp", "transfer_image_task.cpp",
             "transfer_image_task.hpp", "transfer_image_fsm.cpp", "transfer_image_fsm.hpp"):
    entries = [f for f in project.iter("File") if f.findtext("FileName") == name]
    assert len(entries) == 1, name
    assert (project_path.parent / entries[0].findtext("FilePath").replace("\\", "/")).is_file()


def uart10_branch(function):
    start = remote.index("    if (huart == &huart10)", remote.index(function))
    brace = remote.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (remote[end] == "{") - (remote[end] == "}")
        end += 1
    return remote[start:end]


start = remote.index("    // ---- 7. USART10")
startup = remote[start:remote.index("    // ---- 8. 主循环", start)]
stub = r'''
#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX, HAL_UART_RXEVENT_HT=2,
       HAL_OK=0, HAL_ERROR=1, DMA_IT_HT=1 };
struct DMA { bool busy=false; };
inline DMA dma;
struct UART_HandleTypeDef { unsigned gState=HAL_UART_STATE_READY; DMA *hdmarx=&dma; };
inline UART_HandleTypeDef huart10;
inline uint8_t servo_rx_buffer[64];
inline uint32_t tick=100, irq_mask=0;
inline int starts=0, disables=0, event_type=0, aborts=0;
inline bool abort_ok=true;
inline uint32_t HAL_GetTick() { return tick; }
inline uint32_t __get_PRIMASK() { return irq_mask; }
inline void __disable_irq() { irq_mask=1; }
inline void __set_PRIMASK(uint32_t value) { irq_mask=value; }
inline int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *) { return event_type; }
inline int HAL_UART_AbortReceive(UART_HandleTypeDef *) {
    ++aborts; if(!abort_ok) return HAL_ERROR;
    dma.busy=false; return HAL_OK;
}
#define __HAL_DMA_DISABLE_IT(h,f) (++disables)
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_NEFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_FEFLAG(h) ((void)0)
#define __HAL_UART_CLEAR_PEFLAG(h) ((void)0)
namespace HAL::UART {
struct Data { uint8_t *buffer; uint16_t size; };
class IUartDevice {
public:
    std::function<void(const Data&)> callback;
    std::vector<uint8_t> tx;
    unsigned sends=0;
    UART_HandleTypeDef *get_handle() const { return &huart10; }
    void register_rx_callback(std::function<void(const Data&)> fn) { callback=fn; }
    void trigger_rx_callbacks(const Data &d) { assert(!dma.busy); callback(d); }
    bool receive_dma_idle(const Data &d) {
        assert(d.buffer==servo_rx_buffer && d.size==64);
        if(dma.busy) return false;
        ++starts; dma.busy=true;
        std::memset(d.buffer,0xEE,d.size); // Parser must consume data before restart.
        return true;
    }
    bool transmit_dma(const Data &d) {
        ++sends; tx.assign(d.buffer,d.buffer+d.size);
        huart10.gState=HAL_UART_STATE_BUSY_TX; return true;
    }
};
struct Bus { IUartDevice uart; IUartDevice &get_uart10() { return uart; } };
inline Bus bus;
inline Bus &get_uart_bus_instance() { return bus; }
}
'''
checks = r'''
#include "user/core/HAL/UART/uart_hal.hpp"
#include "user/core/BSP/Servo/FashionStarServo.hpp"
BSP::SERVO::FashionStarServo servo(HAL::UART::bus.uart,1);
HAL::UART::Data uart10_rx_data{servo_rx_buffer,sizeof(servo_rx_buffer)};
'''
checks += "void startup() {\n" + startup + "\n}\n"
checks += "void rx(UART_HandleTypeDef *huart,uint16_t Size) {\n" + uart10_branch("void HAL_UARTEx_RxEventCallback") + "\n}\n"
checks += "void error(UART_HandleTypeDef *huart) {\n" + uart10_branch("void HAL_UART_ErrorCallback") + "\n}\n"
checks += r'''
void feed(const uint8_t *data,uint16_t size) {
    std::memcpy(servo_rx_buffer,data,size); dma.busy=false;
    rx(&huart10,size);
}
int main() {
    const uint8_t reply[]={0x05,0x1C,0x0A,0x03,0x01,0x84,0x03,0xB6};
    float angle=0;
    startup(); assert(starts==1 && disables==1);
    event_type=HAL_UART_RXEVENT_HT; rx(&huart10,32);
    assert(starts==1); event_type=0;
    feed(reply,3); assert(!servo.GetAngle(angle));
    feed(reply+3,5); assert(servo.GetAngle(angle) && angle==90);
    tick=201;
    feed(reply,3); assert(!servo.GetAngle(angle));
    error(&huart10); assert(aborts==1 && dma.busy && huart10.gState==HAL_UART_STATE_READY);
    feed(reply+3,5); assert(!servo.GetAngle(angle));
    feed(reply,8); assert(servo.GetAngle(angle) && angle==90);
    const int previous=starts; abort_ok=false;
    error(&huart10); assert(starts==previous);
    assert(HAL::UART::bus.uart.sends==0); // RX and error callbacks never transmit.
    tick=220; assert(servo.SetAngle(45,1000));
    assert(HAL::UART::bus.uart.tx[2]==0x08 && HAL::UART::bus.uart.tx[4]==1);
}
'''
with tempfile.TemporaryDirectory(prefix="servo_uart10_") as directory:
    work = Path(directory)
    for name in ("FashionStarServo.hpp", "FashionStarServo.cpp"):
        target = work / "user/core/BSP/Servo" / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / "user/core/BSP/Servo" / name, target)
    hal = work / "user/core/HAL/UART/uart_hal.hpp"
    hal.parent.mkdir(parents=True, exist_ok=True)
    hal.write_text(stub, encoding="utf-8")
    (work / "test.cpp").write_text(checks, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", ".",
                    "test.cpp", "user/core/BSP/Servo/FashionStarServo.cpp", "-o", "test.exe"],
                   cwd=work, check=True)
    subprocess.run([str(work / "test.exe")], check=True)
print("Servo UART10 routing, split frames, error recovery and task registration passed")
