"""Check BMI088 IRQ configuration and exercise the task's FIFO batch logic."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TASK = (ROOT / "RtosTask/imu_task.cpp").read_text(encoding="utf-8-sig")


class Bmi088ScheduleTest(unittest.TestCase):
    def test_zupt_recovers_after_two_new_still_windows(self):
        header = (ROOT / "user/core/BMI088/bsp_bmi088.h").read_text(encoding="utf-8")
        zupt = header[header.index("class Class_BMI088_OnlineZupt"):header.index("extern Class_BMI088 BSP_BMI088;")]
        start = TASK.index("const bool ", TASK.index("fabsf(accel.Get_Now_Temperature()"))
        poll = TASK[start:TASK.index("#endif", start)]
        code = r"""
#include <cassert>
#include <cmath>
#include <cstdint>
using namespace std;
#define BMI088_USE_ONLINE_ZUPT 1
""" + zupt + r"""
struct {
    float bias[3][1]{};
    int updates=0;
    auto Get_Gyro_Bias() { return bias; }
    void Set_Gyro_Bias(float*) { ++updates; }
} BSP_BMI088;
struct {
    bool ok;
    void Poll(uint64_t,bool,bool valid) { ok=valid; }
    bool Is_Busy() { return false; }
} calibration;
void ApplyCalibrationBias() {}
int main() {
    Class_BMI088_OnlineZupt online_zupt;
    float bias[3]{}, gyro[3]={0.001f,0,0}, accel[3]={0,0,9.80665f};
    online_zupt.Init(bias);
    const bool streaming=true, thermal_ok=true;
    uint32_t transfer_errors=0, sample_overruns=0, calibration_errors=0, calibration_overruns=0;
    for (uint64_t now=1000;now<=2100000;now+=1000) {
        if (now==600000) ++sample_overruns;
        if (now==1200000 || now==1500000) ++transfer_errors;
        struct { uint64_t gyro_timestamp_us, accel_timestamp_us; } task_state{now,now};
        online_zupt.Add_Gyro(gyro,bias,now);
        if (now%5000) online_zupt.Add_Accel(accel,now);
""" + poll + """
#endif
        assert(calibration.ok == (now<600000));
        assert(BSP_BMI088.updates == (now>=501000)+(now>=1101000)+(now>=2001000));
    }
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "zupt.exe"
            subprocess.run(["g++", "-std=c++17", "-x", "c++", "-", "-o", exe],
                           input=code, text=True, check=True)
            subprocess.run([exe], check=True)

    def test_bmi088_disabled(self):
        tasks = (ROOT / "Core/Src/freertos.c").read_text(encoding="utf-8-sig")
        self.assertNotRegex(tasks, r"(?m)^\s*xTaskCreate\(imu_task,")
        config = (ROOT / "user/core/BMI088/bmi088_config.h").read_text(encoding="utf-8-sig")
        self.assertIn("#define BMI088_HEATER_DEFAULT_ENABLE 0", config)
        self.assertIn("g_bmi088_heater_enable != 0U && HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4)", TASK)
        ioc = (ROOT / "tank_gimbal.ioc").read_text()
        for pin in ("PE10", "PE12"):
            self.assertIn(f"{pin}.Signal=GPIO_Input", ioc)
        for name, irq in (("gpio", "EXTI15_10"), ("spi", "SPI2"),
                          ("dma", "DMA2_Stream3"), ("dma", "DMA2_Stream4")):
            source = (ROOT / f"Core/Src/{name}.c").read_text(encoding="utf-8-sig")
            self.assertNotRegex(source, rf"(?m)^\s*HAL_NVIC_EnableIRQ\({irq}_IRQn\)")
            self.assertNotIn(f"NVIC.{irq}_IRQn=true", ioc)

    def test_interrupt_priorities(self):
        ioc = (ROOT / "tank_gimbal.ioc").read_text()
        for name, irqs, priority in (
            ("fdcan", [f"FDCAN{bus}_IT{i}" for bus in (1, 2, 3) for i in (0, 1)], 5),
        ):
            source = (ROOT / f"Core/Src/{name}.c").read_text(encoding="utf-8-sig")
            for irq in irqs:
                self.assertIn(f"HAL_NVIC_SetPriority({irq}_IRQn, {priority}, 0)", source)
                self.assertIn(fr"NVIC.{irq}_IRQn=true\:{priority}\:", ioc)
        self.assertNotIn("__disable_irq()", TASK)

    def test_gyro_notification_and_fifo(self):
        send = TASK[TASK.index("BaseType_t wake ="):TASK.index("portYIELD_FROM_ISR")]
        drain = TASK[TASK.index("bool have_gyro ="):TASK.index("const uint64_t now = NowUs();", TASK.index("bool have_gyro ="))]
        publish = next(line for line in TASK.splitlines() if "Publish(now," in line)
        code = r"""
#include <cassert>
#include <deque>
#include <vector>
enum Kind { Accel, Gyro, Temperature };
struct Sample { Kind kind; };
using BaseType_t = int;
constexpr int pdFALSE=0, pdPASS=1, imu_handle=1;
int sample_overruns=0, wakes=0, outputs=0;
bool streaming=true;
std::deque<Sample> sample_queue;
std::vector<Kind> seen;
void KickTransfer() {}
void vTaskNotifyGiveFromISR(int, int*) { ++wakes; }
int xQueueSendFromISR(auto& q, Sample* s, int*) {
    if (q.size()==4) return pdFALSE;
    q.push_back(*s); return pdPASS;
}
auto uxQueueMessagesWaiting(auto& q) { return q.size(); }
int xQueueReceive(auto& q, Sample* s, int timeout) {
    assert(!timeout && !q.empty());
    *s=q.front(); q.pop_front(); return pdPASS;
}
void ProcessSample(Sample s, int&) { seen.push_back(s.kind); }
void Publish(int,int,bool) { ++outputs; }
void enqueue(Sample sample) {
""" + send + """
}
void poll() {
    int last_temperature=0, now=0, calculating_begin=0, thermal_ok=0;
""" + drain + publish + """
}
int main() {
    enqueue({Accel}); enqueue({Temperature});
    assert(wakes==0);
    poll();
    assert(outputs==0);
    enqueue({Accel}); enqueue({Gyro}); enqueue({Accel}); enqueue({Gyro});
    enqueue({Gyro});
    assert(wakes==2 && sample_overruns==1);
    poll();
    assert(outputs==1 && sample_queue.empty());
    assert((seen==std::vector<Kind>{Accel,Temperature,Accel,Gyro,Accel,Gyro}));
    poll();
    streaming=false; enqueue({Gyro}); poll();
    assert(outputs==1);
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "schedule.exe"
            subprocess.run(["g++", "-std=c++20", "-x", "c++", "-", "-o", exe],
                           input=code, text=True, check=True)
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
