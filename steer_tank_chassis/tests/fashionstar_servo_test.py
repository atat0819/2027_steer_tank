"""Compile the actual servo driver against a UART substitute; no board motion."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
header = root / "user/core/BSP/Servo_uart/FashionStarServo_uart.hpp"
source = header.with_suffix(".cpp")
assert header.is_file(), "Missing FashionStar single-turn servo driver"
assert source.is_file(), "Missing FashionStar servo implementation file"

stub = r'''
#pragma once
#include <cstdint>
#include <vector>
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
struct UART_HandleTypeDef { unsigned gState = HAL_UART_STATE_READY; };
inline uint32_t tick = 100, irq_mask = 0;
inline uint32_t HAL_GetTick() { return tick; }
inline uint32_t __get_PRIMASK() { return irq_mask; }
inline void __disable_irq() { irq_mask = 1; }
inline void __set_PRIMASK(uint32_t value) { irq_mask = value; }
namespace HAL::UART {
struct Data { uint8_t *buffer; uint16_t size; };
class IUartDevice {
public:
    virtual ~IUartDevice() = default;
    virtual UART_HandleTypeDef *get_handle() const = 0;
    virtual bool transmit_dma(const Data &data) = 0;
};
struct TestUart : IUartDevice {
    UART_HandleTypeDef handle;
    bool accept = true;
    std::vector<uint8_t> sent;
    const uint8_t *dma_buffer = nullptr;
    UART_HandleTypeDef *get_handle() const override { return const_cast<UART_HandleTypeDef *>(&handle); }
    bool transmit_dma(const Data &data) override {
        if (!accept) return false;
        sent.assign(data.buffer, data.buffer + data.size);
        dma_buffer = data.buffer;
        handle.gState = HAL_UART_STATE_BUSY_TX;
        return true;
    }
};
struct TestBus { TestUart uart; TestUart &get_uart7() { return uart; } };
inline TestBus bus;
inline TestBus &get_uart_bus_instance() { return bus; }
}
'''

checks = r'''
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include "user/core/HAL/UART/uart_hal.hpp"
#include "user/core/BSP/Servo_uart/FashionStarServo_uart.hpp"
using BSP::SERVO::FashionStarServo;
auto &uart = HAL::UART::bus.uart;
static const uint8_t positive[] = {0x05,0x1c,0x0a,0x03,0x00,0x86,0x03,0xb7};
static const uint8_t negative[] = {0x05,0x1c,0x0a,0x03,0x00,0x0c,0xfe,0x38};
void reset_uart(uint32_t now) {
    tick = now; irq_mask = 0; uart = {};
}
void expect_frame(std::initializer_list<uint8_t> bytes) {
    assert(uart.sent == std::vector<uint8_t>(bytes));
}
void check_near(float value, float expected) { assert(std::fabs(value - expected) < 0.01f); }
int main() {
    // Official golden vectors and nonblocking TX buffer ownership.
    reset_uart(100);
    FashionStarServo servo(uart,0);
    float angle = 1234;
    assert(!servo.GetAngle(angle) && angle == 1234);
    assert(servo.RequestAngle());
    expect_frame({0x12,0x4c,0x0a,0x01,0x00,0x69});
    const auto request = uart.sent;
    assert(!servo.SetAngle(90,500));
    assert(std::memcmp(uart.dma_buffer,request.data(),request.size()) == 0);
    uart.handle.gState = HAL_UART_STATE_READY;
    tick = 110;
    assert(!servo.RequestAngle()); // A read is already awaiting its response.
    assert(!servo.SetAngle(90,500));
    servo.DataUpdate(positive,3);
    assert(!servo.GetAngle(angle));
    servo.DataUpdate(positive+3,5);
    assert(servo.GetAngle(angle)); check_near(angle,90.2f);
    assert(servo.SetAngle(90,500));
    expect_frame({0x12,0x4c,0x08,0x07,0x00,0x84,0x03,0xf4,0x01,0x00,0x00,0xe9});
    uart.handle.gState = HAL_UART_STATE_READY;
    assert(!servo.SetAngle(-100,1000)); // At least 10 ms between commands.
    tick = 120;
    irq_mask = 1;
    assert(servo.SetAngle(-100,1000) && irq_mask == 1);
    expect_frame({0x12,0x4c,0x08,0x07,0x00,0x18,0xfc,0xe8,0x03,0x00,0x00,0x6c});
    irq_mask = 0;

    // Protocol bounds are absolute +/-180, not an arbitrary 0..100 limit.
    reset_uart(200);
    FashionStarServo limits(uart,0);
    assert(!limits.SetAngle(180.1f,1000));
    assert(!limits.SetAngle(-180.1f,1000));
    assert(!limits.SetAngle(std::numeric_limits<float>::quiet_NaN(),1000));
    assert(!limits.SetAngle(std::numeric_limits<float>::infinity(),1000));
    assert(limits.SetAngle(120,1000)); // 20 -> 120 is an application travel of 100 degrees.
    uart.handle.gState = HAL_UART_STATE_READY; tick = 210;
    assert(limits.SetAngle(180,1000));
    uart.handle.gState = HAL_UART_STATE_READY; tick = 220;
    assert(limits.SetAngle(-180,1000));
    uart.handle.gState = HAL_UART_STATE_READY; tick = 230;
    uart.accept = false;
    assert(!limits.RequestAngle());
    uart.accept = true;
    assert(limits.RequestAngle()); // A failed TX must not start a response wait.

    // Fragmentation at every byte boundary, noise, echoes and concatenated replies.
    for (unsigned split=1; split<8; ++split) {
        reset_uart(300);
        FashionStarServo parser(uart,0);
        const uint8_t noise[] = {0x05,0x05,0x12,0x4c,0x0a,0x01,0x00,0x69,0xff};
        parser.DataUpdate(noise,sizeof(noise));
        parser.DataUpdate(positive,split);
        assert(!parser.GetAngle(angle));
        parser.DataUpdate(positive+split,8-split);
        assert(parser.GetAngle(angle)); check_near(angle,90.2f);
        uint8_t combined[16];
        std::memcpy(combined,positive,8); std::memcpy(combined+8,negative,8);
        parser.DataUpdate(combined,sizeof(combined));
        assert(parser.GetAngle(angle)); check_near(angle,-50);
    }

    reset_uart(400);
    FashionStarServo invalid(uart,0);
    invalid.DataUpdate(positive,8);
    tick = 480;
    for (unsigned index : {0U,1U,2U,3U,4U,7U}) {
        uint8_t bad[8]; std::memcpy(bad,negative,8); bad[index] ^= 1;
        invalid.DataUpdate(bad,8);
        assert(invalid.GetAngle(angle)); check_near(angle,90.2f);
    }
    const uint8_t wrong_id[] = {0x05,0x1c,0x0a,0x03,0x01,0x0c,0xfe,0x39};
    const uint8_t outside_range[] = {0x05,0x1c,0x0a,0x03,0x00,0x09,0x07,0x3e};
    invalid.DataUpdate(wrong_id,8); invalid.DataUpdate(outside_range,8);
    tick = 501;
    assert(!invalid.GetAngle(angle)); // Invalid replies never refresh the timestamp.
    invalid.DataUpdate(positive,4);
    invalid.ResetReceiveBuffer();
    invalid.DataUpdate(positive+4,4);
    assert(!invalid.GetAngle(angle));
    invalid.DataUpdate(negative,8);
    assert(invalid.GetAngle(angle)); check_near(angle,-50);

    // Missing feedback and tick wrap must not stall future requests forever.
    reset_uart(600);
    FashionStarServo timeout(uart,0);
    assert(timeout.RequestAngle());
    uart.handle.gState = HAL_UART_STATE_READY;
    tick = 699; assert(!timeout.SetAngle(100,1000));
    tick = 700; assert(timeout.SetAngle(100,1000));
    reset_uart(900);
    FashionStarServo polling(uart,0);
    assert(polling.RequestAngle());
    uart.handle.gState = HAL_UART_STATE_READY;
    tick = 1000;
    assert(!polling.RequestAngle()); // A timed-out query yields one poll interval to motion.
    tick = 1010;
    assert(polling.SetAngle(100,1000));
    reset_uart(0xfffffff0U);
    FashionStarServo wrap(uart,0);
    assert(wrap.RequestAngle()); wrap.DataUpdate(positive,8);
    uart.handle.gState = HAL_UART_STATE_READY;
    tick = 4;
    assert(wrap.GetAngle(angle) && wrap.SetAngle(100,1000));
    tick = 85; assert(!wrap.GetAngle(angle));
    reset_uart(800);
    FashionStarServo broadcast(uart,255);
    assert(!broadcast.RequestAngle() && !broadcast.SetAngle(0,1000));
    assert(!broadcast.Release());
    assert(irq_mask == 0);

    // Release waits for DMA/minimum spacing, but never for a pending query timeout.
    reset_uart(850);
    FashionStarServo release(uart,0);
    assert(release.RequestAngle());
    const auto active_query=uart.sent;
    assert(!release.Release());
    assert(std::memcmp(uart.dma_buffer,active_query.data(),active_query.size())==0);
    uart.handle.gState=HAL_UART_STATE_READY;
    tick=859; assert(!release.Release());
    tick=860; assert(release.Release());
    expect_frame({0x12,0x4c,0x18,0x04,0x00,0x10,0x00,0x00,0x8a});
    uart.handle.gState=HAL_UART_STATE_READY;
    tick=870; assert(release.SetAngle(0,1000));

    // The constructor chooses the UART for both reads and motion commands.
    reset_uart(900);
    HAL::UART::TestUart other_uart;
    FashionStarServo other_servo(other_uart,3);
    assert(other_servo.RequestAngle() && uart.sent.empty());
    assert(other_uart.sent == std::vector<uint8_t>({0x12,0x4c,0x0a,0x01,0x03,0x6c}));
    const uint8_t other_reply[] = {0x05,0x1c,0x0a,0x03,0x03,0x86,0x03,0xba};
    other_servo.DataUpdate(other_reply,8);
    assert(other_servo.GetAngle(angle)); check_near(angle,90.2f);
    other_uart.handle.gState = HAL_UART_STATE_READY;
    tick = 910;
    assert(other_servo.SetAngle(90,500) && uart.sent.empty());
    assert(other_uart.sent == std::vector<uint8_t>({0x12,0x4c,0x08,0x07,0x03,0x84,0x03,0xf4,0x01,0x00,0x00,0xec}));
}
'''

with tempfile.TemporaryDirectory(prefix="fashionstar_servo_") as directory:
    work = Path(directory)
    servo_dir = work / "user/core/BSP/Servo_uart"
    servo_dir.mkdir(parents=True)
    shutil.copy2(header, servo_dir / header.name)
    shutil.copy2(source, servo_dir / source.name)
    uart_dir = work / "user/core/HAL/UART"
    uart_dir.mkdir(parents=True)
    (uart_dir / "uart_hal.hpp").write_text(stub, encoding="utf-8")
    (work / "test.cpp").write_text(checks, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-I", ".", "test.cpp", "user/core/BSP/Servo_uart/FashionStarServo_uart.cpp",
                    "-o", "test.exe"], cwd=work, check=True)
    subprocess.run([str(work / "test.exe")], check=True)
print("FashionStar single-turn protocol, RX parsing and DMA ownership passed")
