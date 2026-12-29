"""Host-check the production USB JustFloat sender with up to 30 channels."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
buffer = re.search(r"uint8_t send_str2\[[^;]+\];", source).group()
start = source.index("void vofa_sendN(const float *data, uint8_t count)\n{")
sender = source[start:source.index("\n}", start) + 2]
sample_start = source.index("void vofa_send_usb_sample(")
sample_sender = source[sample_start:source.index("\n}", sample_start) + 2]
pitch_id_start = source.index("void vofa_send_pitch_id_sample(")
pitch_id_sender = source[pitch_id_start:source.index("\n}", pitch_id_start) + 2]
assert source.index("Gimbal485_UpdateFeedback(feedback);") < source.index("vofa_send_pitch_id_sample(") < source.index("Watchdog_RecordHeartbeat(WATCHDOG_TASK_CAN_SEND);")
assert "vofa_send_imu(bmi);" not in source
imu_start = source.index("static void vofa_send_imu(const BMI088_State &bmi)\n{")
imu_sender = source[imu_start:source.index("\n}", imu_start) + 2]
rtos = (root / "Core/Src/freertos.c").read_text(encoding="utf-8")
start_default = rtos.index("void StartDefaultTask(void *argument)\n{")
default_body = rtos[start_default:rtos.index("\n}", start_default)]
assert default_body.index("MX_USB_DEVICE_Init();") < default_body.index("vTaskDelete(NULL);")
assert "vofa_send_imu" not in default_body

code = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cmath>
#include "imu_task.hpp"
constexpr float kPi = 3.14159265358979323846f;
static uint32_t now_ms = 1250;
uint32_t HAL_GetTick() { return now_ms; }
static bool locked;
void taskENTER_CRITICAL() { assert(!locked); locked = true; }
void taskEXIT_CRITICAL() { assert(locked); locked = false; }
struct {
    uint32_t frames = 0;
    uint32_t GetFrameCount() { assert(locked); return frames; }
    uint32_t GetLastFrameMs() { assert(locked); return 1200; }
    float GetAngle(int i) { assert(locked); return 30+i; }
    float GetGyro(int i) { assert(locked); return 40+i; }
    float GetAcc(int i) { assert(locked); return i-1; }
} imu;
void fill_sample(BMI088_State *s) {
    s->gyro_timestamp_us=1100000; s->accel_timestamp_us=1050000;
    for (int i=0;i<3;++i) {
        s->euler_rad[i]=(i+1)*kPi/6;
        s->gyro_cal_rad_s[i]=-(i+1)*kPi/18;
        s->gyro_rad_s[i]=(i+1)*kPi/36;
        s->accel_mps2[i]=i+7;
    }
    s->temperature_c=49.5f; s->sample_overruns=3;
    s->online=1;
}
constexpr unsigned USBD_STATE_CONFIGURED=3;
struct USBD_CDC_HandleTypeDef { uint32_t TxState = 0; } cdc;
struct { void *pClassData = &cdc; unsigned dev_state=0; } hUsbDeviceHS;
unsigned calls = 0;
uint16_t sent_length = 0;
uint8_t captured[124] = {};
uint8_t CDC_Transmit_HS(uint8_t *, uint16_t);
BUFFER
SENDER
SAMPLE_SENDER
PITCH_ID_SENDER
IMU_SENDER
uint8_t CDC_Transmit_HS(uint8_t *data, uint16_t length) {
    assert(length <= sizeof(captured) && length <= sizeof(send_str2));
    std::memcpy(captured, data, length);
    sent_length = length;
    ++calls;
    cdc.TxState = 1;
    return 0;
}
int main() {
    float data[31];
    for (unsigned i = 0; i < 31; ++i)
        data[i] = (i % 2 ? -1.0f : 1.0f) * (i + 0.25f);

    vofa_sendN(data, 30);
    assert(calls == 1);
    assert(sent_length == 124 && "30 channels must produce a 124-byte frame");
    assert(std::memcmp(captured, data, 120) == 0);
    const uint8_t tail[] = {0x00, 0x00, 0x80, 0x7F};
    assert(std::memcmp(captured + 120, tail, sizeof(tail)) == 0);

    // A pending USB transfer must keep its backing buffer unchanged.
    uint8_t pending[sizeof(send_str2)];
    std::memcpy(pending, send_str2, sizeof(pending));
    data[0] = 99.0f;
    vofa_sendN(data, 30);
    assert(calls == 1 && std::memcmp(pending, send_str2, sizeof(pending)) == 0);
    cdc.TxState = 0;
    vofa_sendN(nullptr, 30);
    vofa_sendN(data, 0);
    hUsbDeviceHS.pClassData = nullptr;
    vofa_sendN(data, 30);
    assert(calls == 1);
    hUsbDeviceHS.pClassData = &cdc;

    const uint8_t counts[] = {1, 6, 10, 30, 31, 255};
    for (uint8_t count : counts) {
        cdc.TxState = 0;
        const unsigned before = calls;
        vofa_sendN(data, count);
        const unsigned channels = count > 30 ? 30 : count;
        assert(calls == before + 1 && sent_length == (channels + 1) * 4);
        assert(std::memcmp(captured, data, channels * 4) == 0);
        assert(std::memcmp(captured + channels * 4, tail, sizeof(tail)) == 0);
    }

    cdc.TxState = 0;
    const unsigned before = calls;
    const float sample[] = {1.25f, -2.5f, 0.0f, 3.75f};
    vofa_send_usb_sample(sample[0], sample[1], sample[2], sample[3]);
    assert(calls == before + 1 && sent_length == 20);
    assert(std::memcmp(captured, sample, sizeof(sample)) == 0);
    assert(std::memcmp(captured + sizeof(sample), tail, sizeof(tail)) == 0);
    std::memcpy(pending, send_str2, sizeof(pending));
    vofa_send_usb_sample(9.0f, 8.0f, 7.0f, 6.0f);
    assert(calls == before + 1 && std::memcmp(pending, send_str2, sizeof(pending)) == 0);
    cdc.TxState = 0;
    hUsbDeviceHS.pClassData = nullptr;
    vofa_send_usb_sample(9.0f, 8.0f, 7.0f, 6.0f);
    assert(calls == before + 1);
    hUsbDeviceHS.pClassData = &cdc;
    cdc.TxState = 0;
    const unsigned pitch_before = calls;
    vofa_send_pitch_id_sample(1.25f, -0.5f, 0.75f, 2.5f, 2.25f, -1.2f, 0.8f,
                              -0.48f, 0.72f, -0.3f, 0.6f, true, false, true, 3U);
    assert(calls == pitch_before + 1 && sent_length == 64);
    const float expected_pitch_id[15] = {
        1.25f, -0.5f, 0.75f, 2.5f, 2.25f, -1.2f, 0.8f,
        -0.48f, 0.72f, -0.3f, 0.6f, 1.0f, 0.0f, 1.0f, 3.0f
    };
    assert(std::memcmp(captured, expected_pitch_id, sizeof(expected_pitch_id)) == 0);
    assert(std::memcmp(captured + sizeof(expected_pitch_id), tail, sizeof(tail)) == 0);
    std::memcpy(pending, send_str2, sizeof(pending));
    vofa_send_pitch_id_sample(9.0f, 8.0f, 7.0f, 6.0f, 5.0f, 4.0f, 3.0f,
                              2.0f, 1.0f, 0.0f, -1.0f, false, true, false, 7U);
    assert(calls == pitch_before + 1 && std::memcmp(pending, send_str2, sizeof(pending)) == 0);
    cdc.TxState = 0;
    hUsbDeviceHS.pClassData = nullptr;
    vofa_send_pitch_id_sample(9.0f, 8.0f, 7.0f, 6.0f, 5.0f, 4.0f, 3.0f,
                              2.0f, 1.0f, 0.0f, -1.0f, false, true, false, 7U);
    assert(calls == pitch_before + 1);
    hUsbDeviceHS.pClassData = &cdc;
    cdc.TxState = 0;
    vofa_send_pitch_id_sample(2.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f, 0.0f, 0.0f, false, true, false, 4U);
    assert(calls == pitch_before + 2 && sent_length == 64);
    float bool_flags[4];
    std::memcpy(bool_flags, captured + 11 * 4, sizeof(bool_flags));
    assert(bool_flags[0] == 0.0f && bool_flags[1] == 1.0f && bool_flags[2] == 0.0f && bool_flags[3] == 4.0f);
    float ch[30];
    BMI088_State bmi{};
    fill_sample(&bmi);
    vofa_send_imu(bmi);
    assert(calls==pitch_before+2);
    hUsbDeviceHS.dev_state=USBD_STATE_CONFIGURED;
    cdc.TxState=1;
    vofa_send_imu(bmi);
    assert(calls==pitch_before+2);
    cdc.TxState=0;
    vofa_send_imu(bmi);
    std::memcpy(ch, captured, sizeof(ch));
    assert(ch[5]==0 && ch[28]==0);
    imu.frames=42;
    cdc.TxState=0;
    vofa_send_imu(bmi);
    assert(!locked && sent_length==124 && std::memcmp(captured+120,tail,4)==0);
    std::memcpy(ch, captured, sizeof(ch));
    const float expected[30] = {1.25f,1.1f,1.05f,1.2f,1,1,30,60,90,32,31,30,
        -10,-20,-30,40,41,42,5,10,15,7,8,9,-9.80665f,0,9.80665f,49.5f,42,3};
    for (unsigned i=0;i<30;++i) assert(std::fabs(ch[i]-expected[i])<1e-4f);
    now_ms=1300;
    cdc.TxState=0;
    vofa_send_imu(bmi);
    std::memcpy(ch, captured, sizeof(ch));
    assert(ch[5]==0 && ch[28]==42);
}
'''.replace("BUFFER", buffer).replace("SAMPLE_SENDER", sample_sender).replace("PITCH_ID_SENDER", pitch_id_sender).replace("IMU_SENDER", imu_sender).replace("SENDER", sender)

with tempfile.TemporaryDirectory(prefix="usb_vofa_") as directory:
    cpp, exe = Path(directory) / "test.cpp", Path(directory) / "test.exe"
    cpp.write_text(code, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-I"+str(root/"RtosTask"), "-I"+str(root/"user/core"), str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: USB JustFloat 30 channels, payload/tail, bounds and busy guards")
print("PASS: USB four-channel sample order, frame length and unavailable/busy guards")
print("PASS: USB 15-channel Pitch ID order, 64-byte frame, flags/state and unavailable/busy guards")
