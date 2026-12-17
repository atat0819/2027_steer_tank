#include "imu_task.hpp"
#include "BSP/BMI088/bsp_bmi088.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "spi.h"
#include "tim.h"
#include <string.h>
#include <math.h>

/* 对外全局控制与状态快照变量：加热开关、校准指令(1=开始/2=取消)、任务发布的最新姿态快照。 */
volatile uint8_t g_bmi088_heater_enable = BMI088_HEATER_DEFAULT_ENABLE;
volatile uint8_t g_bmi088_calibration_command = 0;
volatile BMI088_State g_bmi088_state = {};

namespace {
/* ISR 到任务之间的采样队列条目：锁存中断触发时刻的 64 位微秒时间戳，避免总线排队引入时延抖动。 */
enum SampleKind : uint8_t { None, Accel, Gyro, Temperature };
struct Sample
{
    uint64_t timestamp_us;
    SampleKind kind;
    uint8_t bytes[6];
};

Class_BMI088_Accel accel;
Class_BMI088_Gyro gyro;
Class_BMI088_StaticCalibration calibration;
Class_BMI088_OnlineZupt online_zupt;
uint32_t calibration_errors, calibration_overruns;
BMI088_State task_state = {};
volatile uint32_t transfer_errors;
volatile uint32_t sample_overruns;
QueueHandle_t sample_queue;
/* SPI2 共享总线流式采集与仲裁状态：加速度(PC0)与陀螺仪(PC3)共用 SPI2，通过 active_kind/pending 排队串行收发。 */
volatile bool streaming;
volatile SampleKind active_kind = None;
uint64_t active_timestamp;
uint64_t transfer_start_us;
bool pending[4] = {};
uint64_t pending_timestamp[4] = {};
uint32_t clock_previous;
uint64_t clock_epoch;
/* 角加速度滤波与多圈 Yaw 连续解缠绕的跨帧历史状态。 */
uint64_t prev_gyro_cal_us = 0;
float prev_gyro_cal[3] = {};
bool has_prev_yaw = false;
float prev_yaw_rad = 0.0f;

// Keil places ordinary static data in AXI SRAM (verified in the link map).
// The existing board enables I-cache only; these DMA buffers are line-aligned.
alignas(32) uint8_t spi_tx[32];
alignas(32) uint8_t spi_rx[32];

/* 读取 1 MHz 的 32 位 TIM2 计数器并自动累加高 32 位溢出演进，拼成单调不回绕的 64 位微秒时钟。 */
uint64_t NowUs()
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t count = TIM2->CNT;
    if (count < clock_previous) clock_epoch += (1ULL << 32);
    clock_previous = count;
    const uint64_t result = clock_epoch + count;
    __set_PRIMASK(interrupt_mask);
    return result;
}

/* 若静态校准刚产出新的陀螺仪零偏，则同步应用到 EKF 与在线 ZUPT 基准。 */
void ApplyCalibrationBias()
{
    float bias[3];
    if (calibration.Take_Bias_Update(bias))
    {
        BSP_BMI088.Set_Gyro_Bias(bias);
        online_zupt.Set_Baseline(bias);
    }
}

/* 消费外部下发的静态校准命令（1=启动校准，2=主动取消）。 */
void ProcessCalibrationCommand(uint64_t now)
{
    ApplyCalibrationBias();
    taskENTER_CRITICAL();
    const uint8_t command = g_bmi088_calibration_command;
    g_bmi088_calibration_command = 0;
    taskEXIT_CRITICAL();
    if (command == 1)
    {
        const auto bias = BSP_BMI088.Get_Gyro_Bias();
        const float xyz[3] = {bias[0][0], bias[1][0], bias[2][0]};
        if (calibration.Start(now, xyz))
        {
            calibration_errors = transfer_errors;
            calibration_overruns = sample_overruns;
        }
    }
    else if (command == 2) calibration.Abort(BMI088_CAL_CANCELLED);
    ApplyCalibrationBias();
}

/* 对校准后的角速度做帧间差分，经 25 Hz 一阶低通滤波得到角加速度；断流超过 100 ms 自动清零。 */
void UpdateAngularAccel(const float w[3], uint64_t ts)
{
    if (prev_gyro_cal_us == 0 || ts <= prev_gyro_cal_us || ts - prev_gyro_cal_us > 100000ULL)
    {
        if (prev_gyro_cal_us != 0 && ts > prev_gyro_cal_us)
            memset(task_state.angular_accel_rad_s2, 0, sizeof(task_state.angular_accel_rad_s2));
        for (unsigned i = 0; i < 3; ++i) prev_gyro_cal[i] = w[i];
        prev_gyro_cal_us = ts;
        return;
    }
    const float dt = static_cast<float>(ts - prev_gyro_cal_us) * 1.0e-6f;
    const float alpha = dt / (0.0063661977f + dt); // 25 Hz 1st-order LPF (tau = 1/(2*pi*25)).
    for (unsigned i = 0; i < 3; ++i)
    {
        const float raw_acc = (w[i] - prev_gyro_cal[i]) / dt;
        if (isfinite(raw_acc))
            task_state.angular_accel_rad_s2[i] += alpha * (raw_acc - task_state.angular_accel_rad_s2[i]);
        prev_gyro_cal[i] = w[i];
    }
    prev_gyro_cal_us = ts;
}

/* 拉高加速度计(PC0)与陀螺仪(PC3)片选，释放 SPI2 总线。 */
void DeselectAll()
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_3, GPIO_PIN_SET);
}

/* 判断当前正在进行的单笔 SPI DMA 传输是否卡死超过 2 ms。 */
bool TransferTimedOut(uint64_t now)
{
    return active_kind != None && now >= transfer_start_us && now - transfer_start_us > 2000;
}

/* 在临界区内将任务私有工作副本 task_state 原子拷贝至全局快照 g_bmi088_state，避免多任务读取撕裂。 */
void CommitState()
{
    const auto bias = BSP_BMI088.Get_Gyro_Bias();
    for (unsigned i = 0; i < 3; ++i) task_state.gyro_bias_rad_s[i] = bias[i][0];
    task_state.calibration_state = static_cast<uint8_t>(calibration.Get_State());
    task_state.calibration_progress = calibration.Get_Progress();
    task_state.calibration_drift_deg_min = calibration.Get_Drift_Deg_Min();
    taskENTER_CRITICAL();
    task_state.voltage_valid = BMI088_Voltage_Read(&task_state.supply_voltage_v, &task_state.supply_adc_raw) ? 1 : 0;
    task_state.transfer_errors = transfer_errors;
    task_state.sample_overruns = sample_overruns;
    memcpy(const_cast<BMI088_State *>(&g_bmi088_state), &task_state, sizeof(task_state));
    taskEXIT_CRITICAL();
}

/* SPI2 总线 DMA 仲裁调度器：按时间最早优先原则发出待处理的 Gyro / Accel / Temperature DMA 读取。 */
void KickTransfer()
{
    // Called with interrupts masked, or by a non-preempting priority-5 ISR.
    if (!streaming || active_kind != None) return;
    // H7 EOT may precede the TX-DMA IRQ; leave pending requests for the task.
    if (HAL_SPI_GetState(&hspi2) != HAL_SPI_STATE_READY ||
        HAL_DMA_GetState(hspi2.hdmarx) != HAL_DMA_STATE_READY ||
        HAL_DMA_GetState(hspi2.hdmatx) != HAL_DMA_STATE_READY) return;
    /* 优先服务时间戳更早的 Accel/Gyro，Temperature 优先级最低仅在空闲时插空读取。 */
    SampleKind next = None;
    if (pending[Accel]) next = Accel;
    if (pending[Gyro] && (next == None || pending_timestamp[Gyro] < pending_timestamp[next])) next = Gyro;
    if (next == None && pending[Temperature]) next = Temperature;
    if (next == None) return;

    memset(spi_tx, 0, sizeof(spi_tx));
    const bool is_accel = next != Gyro;
    /* BMI088 陀螺仪 SPI 读为 1 地址 + 6 数据(7B)；加速度计与温度须多 1 个 Dummy 废字节(8B / 4B)。 */
    const uint16_t length = next == Gyro ? 7 : (next == Accel ? 8 : 4);
    spi_tx[0] = static_cast<uint8_t>((next == Accel ? 0x12 : next == Gyro ? 0x02 : 0x22) | 0x80);
    active_kind = next;
    active_timestamp = pending_timestamp[next];
    transfer_start_us = NowUs();
    HAL_GPIO_WritePin(GPIOC, is_accel ? GPIO_PIN_0 : GPIO_PIN_3, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx, spi_rx, length);
    if (status == HAL_OK)
        pending[next] = false;
    else
    {
        /* 中断内严禁阻塞中止 SPI，只置位停止流标志并立即关闭加热，交由任务主循环恢复。 */
        DeselectAll();
        active_kind = None;
        streaming = false; // Task performs recovery; never abort inside this ISR.
        ++transfer_errors;
        BMI088_IO_SetHeaterDuty(0);
    }
}

/* 异常停机与重连前的安全收尾：先关加热 PWM 防干烧，再中止 SPI 与双路 DMA 并释放片选。 */
void StopStreaming()
{
    calibration.Abort(BMI088_CAL_DATA_FAILED);
    ApplyCalibrationBias();
    online_zupt.Reset();
    prev_gyro_cal_us = 0;
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    streaming = false;
    BMI088_IO_SetHeaterDuty(0);
    memset(pending, 0, sizeof(pending));
    __set_PRIMASK(interrupt_mask);
    HAL_SPI_Abort(&hspi2);
    // SPI_DMAError clears CFG1 request bits before the user callback. In that
    // case HAL_SPI_Abort may skip a still-busy partner DMA stream entirely.
    if (HAL_DMA_GetState(hspi2.hdmarx) != HAL_DMA_STATE_READY) HAL_DMA_Abort(hspi2.hdmarx);
    if (HAL_DMA_GetState(hspi2.hdmatx) != HAL_DMA_STATE_READY) HAL_DMA_Abort(hspi2.hdmatx);
    const uint32_t finish_mask = __get_PRIMASK();
    __disable_irq();
    active_kind = None;
    DeselectAll();
    BMI088_IO_SetHeaterDuty(0);
    __set_PRIMASK(finish_mask);
}

/* 启动异步流采集：初始化完成后挂起首拍全量采样，触发首次 DMA 链式读取。 */
void StartStreaming()
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const uint64_t now = NowUs();
    pending[Accel] = pending[Gyro] = pending[Temperature] = true;
    pending_timestamp[Accel] = pending_timestamp[Gyro] = pending_timestamp[Temperature] = now;
    streaming = true;
    KickTransfer();
    __set_PRIMASK(interrupt_mask);
}

/* 挂起一次芯片温度读取请求（在 128 ms 温控周期内由主循环调用）。 */
void RequestTemperature(uint64_t now)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    pending[Temperature] = true;
    pending_timestamp[Temperature] = now;
    KickTransfer();
    __set_PRIMASK(interrupt_mask);
}

/* 解码单包传感器原始字节，并分发至四元数 EKF、静态校准器与在线零偏跟踪器(ZUPT)。 */
void ProcessSample(const Sample &sample, uint64_t &last_temperature)
{
    if (sample.kind == Accel)
    {
        accel.Decode_Accel(sample.bytes);
        const auto a = accel.Get_Raw_Accel();
        const float xyz[3] = {a[0][0], a[1][0], a[2][0]};
        BSP_BMI088.Push_Accel(xyz, sample.timestamp_us);
        calibration.Add_Accel(xyz, sample.timestamp_us);
        online_zupt.Add_Accel(xyz, sample.timestamp_us);
        for (unsigned i = 0; i < 3; ++i) task_state.accel_mps2[i] = xyz[i];
        task_state.accel_timestamp_us = sample.timestamp_us;
        ++task_state.accel_samples;
    }
    else if (sample.kind == Gyro)
    {
        gyro.Decode_Gyro(sample.bytes);
        const auto w = gyro.Get_Raw_Gyro();
        const float xyz[3] = {w[0][0], w[1][0], w[2][0]};
        const auto cur_bias_mat = BSP_BMI088.Get_Gyro_Bias();
        const float cur_bias[3] = {cur_bias_mat[0][0], cur_bias_mat[1][0], cur_bias_mat[2][0]};
        if (BSP_BMI088.Push_Gyro(xyz, sample.timestamp_us))
        {
            const auto cw = BSP_BMI088.Get_Original_Gyro();
            const float w_cal[3] = {cw[0][0], cw[1][0], cw[2][0]};
            UpdateAngularAccel(w_cal, sample.timestamp_us);
            for (unsigned i = 0; i < 3; ++i) task_state.gyro_cal_rad_s[i] = w_cal[i];
        }
        calibration.Add_Gyro(xyz, sample.timestamp_us);
        online_zupt.Add_Gyro(xyz, cur_bias, sample.timestamp_us);
        for (unsigned i = 0; i < 3; ++i) task_state.gyro_rad_s[i] = xyz[i];
        task_state.gyro_timestamp_us = sample.timestamp_us;
        ++task_state.gyro_samples;
    }
    else
    {
        accel.Decode_Temperature(sample.bytes);
        last_temperature = sample.timestamp_us;
    }
    ApplyCalibrationBias();
}

/* 刷新 EKF 输出姿态、更新多圈连续 Yaw 与在线健康状态，并原子提交全局快照。 */
void Publish(uint64_t now, uint64_t calculating_begin, bool thermal_ok = false)
{
    BSP_BMI088.Update_Output(now);
    auto q = BSP_BMI088.Get_Quaternion();
    const auto angles = BSP_BMI088.Get_Euler_Angle();
    // Recheck IRQ-owned health under the same mask as the final acceptance.
    // No matrix prediction or blocking HAL operation runs in this short section.
    taskENTER_CRITICAL();
    if (calibration.Is_Busy())
    {
        float voltage;
        const bool fresh = streaming && transfer_errors == calibration_errors &&
            sample_overruns == calibration_overruns && now >= task_state.gyro_timestamp_us &&
            now >= task_state.accel_timestamp_us && now - task_state.gyro_timestamp_us < 5000 &&
            now - task_state.accel_timestamp_us < 5000;
        calibration.Poll(now, thermal_ok && g_bmi088_heater_enable != 0 && BMI088_IO_GetSupplyVoltage(&voltage), fresh);
    }
    calibration.Add_Yaw(angles[0][0], now);
    ApplyCalibrationBias();
    taskEXIT_CRITICAL();
    for (unsigned i = 0; i < 4; ++i) task_state.quaternion[i] = q[i];
    for (unsigned i = 0; i < 3; ++i)
    {
        task_state.euler_rad[i] = angles[i][0];
    }
    /* 对 EKF 输出的 [-pi, pi] Yaw 做连续解缠绕，累加为多圈无跳变角度 add_yaw_rad。 */
    if (BSP_BMI088.Is_Ready() && isfinite(angles[0][0]))
    {
        if (!has_prev_yaw) { prev_yaw_rad = task_state.add_yaw_rad = angles[0][0]; has_prev_yaw = true; }
        else
        {
            float dy = angles[0][0] - prev_yaw_rad;
            while (dy > 3.14159265358979323846f) dy -= 6.28318530717958647692f;
            while (dy < -3.14159265358979323846f) dy += 6.28318530717958647692f;
            task_state.add_yaw_rad += dy;
            prev_yaw_rad = angles[0][0];
        }
    }
    task_state.temperature_c = accel.Get_Now_Temperature();
    task_state.stale_samples = BSP_BMI088.Get_Dropped_Sample_Count();
    if (calculating_begin != 0)
        task_state.calculating_time_us = static_cast<uint32_t>(NowUs() - calculating_begin);
    task_state.heater_enabled = accel.Get_Heater_Enable() && streaming ? 1 : 0;
    task_state.online = streaming && BSP_BMI088.Is_Ready() &&
        task_state.gyro_timestamp_us != 0 && task_state.accel_timestamp_us != 0 &&
        now - task_state.gyro_timestamp_us < 100000 &&
        now - task_state.accel_timestamp_us < 100000;
    CommitState();
}
} // namespace

/* 阻塞式 SPI 读寄存器：仅允许在流采集启动前的初始化阶段使用，严禁在 DMA 流运行时抢占总线。 */
bool BMI088_IO_Read(bool is_accel, uint8_t address, uint8_t *data, uint16_t length)
{
    if (streaming || length > 6) return false;
    uint8_t tx[8] = {};
    uint8_t rx[8] = {};
    tx[0] = address | 0x80;
    const uint16_t offset = is_accel ? 2 : 1;
    HAL_GPIO_WritePin(GPIOC, is_accel ? GPIO_PIN_0 : GPIO_PIN_3, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, length + offset, 5);
    DeselectAll();
    if (status != HAL_OK) return false;
    memcpy(data, rx + offset, length);
    return true;
}

/* 阻塞式 SPI 写寄存器：同样仅限初始化阶段调用。 */
bool BMI088_IO_Write(bool is_accel, uint8_t address, uint8_t value)
{
    if (streaming) return false;
    uint8_t tx[2] = {address, value};
    HAL_GPIO_WritePin(GPIOC, is_accel ? GPIO_PIN_0 : GPIO_PIN_3, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, tx, sizeof(tx), 5);
    DeselectAll();
    return status == HAL_OK;
}

void BMI088_IO_DelayMs(uint32_t milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

/* 设置加热电阻 PWM 占空比（TIM3_CH4）：强制联锁流状态、加热开关与有效供电电压，异常一律输出 0。 */
void BMI088_IO_SetHeaterDuty(uint16_t compare)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    if (!streaming || g_bmi088_heater_enable == 0) compare = 0;
    float voltage;
    if (compare != 0 && !BMI088_IO_GetSupplyVoltage(&voltage)) compare = 0;
    if (compare > BMI088_HEATER_MAX_COMPARE) compare = BMI088_HEATER_MAX_COMPARE;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, compare);
    __set_PRIMASK(interrupt_mask);
}

bool BMI088_IO_GetSupplyVoltage(float *voltage_v)
{
    return BMI088_Voltage_Read(voltage_v, nullptr);
}

/* 外部数据就绪中断回调：PIN_10=加速度 DRDY，PIN_12=陀螺仪 DRDY；第一时间锁存采样时刻并触发 DMA。 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (!streaming || (pin != GPIO_PIN_10 && pin != GPIO_PIN_12)) return;
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const SampleKind kind = pin == GPIO_PIN_10 ? Accel : Gyro;
    if (pending[kind]) ++sample_overruns;
    pending[kind] = true;
    pending_timestamp[kind] = NowUs();
    KickTransfer();
    __set_PRIMASK(interrupt_mask);
}

/* SPI DMA 收发完成中断回调：提取有效负载入队，立即链式发起另一路排队传输并唤醒 imu_task。 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *handle)
{
    if (handle != &hspi2 || !streaming || active_kind == None) return;
    DeselectAll();
    Sample sample = {};
    sample.kind = active_kind;
    sample.timestamp_us = active_timestamp;
    const unsigned offset = active_kind == Gyro ? 1 : 2;
    memcpy(sample.bytes, spi_rx + offset, active_kind == Temperature ? 2 : 6);
    active_kind = None;
    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(sample_queue, &sample, &wake) != pdPASS)
        ++sample_overruns;
    KickTransfer();
    portYIELD_FROM_ISR(wake);
}

/* SPI 总线错误中断回调：释放片选、立刻切断加热并停流，等待任务主循环重新初始化恢复。 */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *handle)
{
    if (handle != &hspi2) return;
    DeselectAll();
    streaming = false;
    ++transfer_errors;
    BMI088_IO_SetHeaterDuty(0);
}

/* 任务上下文只读快照接口：原子拷贝 g_bmi088_state 并以当前时刻复核 100 ms 数据新鲜度。 */
uint8_t BMI088_GetState(BMI088_State *state)
{
    if (state == nullptr) return 0;
    taskENTER_CRITICAL();
    memcpy(state, const_cast<const BMI088_State *>(&g_bmi088_state), sizeof(*state));
    state->voltage_valid = BMI088_Voltage_Read(&state->supply_voltage_v, &state->supply_adc_raw) ? 1 : 0;
    taskEXIT_CRITICAL();
    if (!streaming) state->online = 0;
    if (state->online)
    {
        const uint64_t now = NowUs();
        if (now - state->gyro_timestamp_us >= 100000 || now - state->accel_timestamp_us >= 100000)
            state->online = 0;
    }
    return state->online;
}

/* BMI088 主任务（事件驱动 + 1 ms 看门狗超时）：负责初始化/重连、EKF 解算、零偏追踪与恒温控制。 */
void imu_task(void *)
{
    sample_queue = xQueueCreate(32, sizeof(Sample));
    if (sample_queue == nullptr || HAL_TIM_Base_Start(&htim2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
    {
        BMI088_IO_SetHeaterDuty(0);
        ++task_state.init_failures;
        CommitState();
        vTaskDelete(nullptr);
        return;
    }
    uint64_t last_temperature = 0;
    uint64_t last_heater_tick = 0;
    uint64_t stream_started = 0;
    {
        const auto init_bias = BSP_BMI088.Get_Gyro_Bias();
        const float baseline[3] = {init_bias[0][0], init_bias[1][0], init_bias[2][0]};
        online_zupt.Init(baseline);
    }
    BMI088_Voltage_Start(); // Keep voltage measurement active even with heater OFF.
    for (;;)
    {
        BMI088_Voltage_Poll();
        if (!streaming)
        {
            /* 断流或首次启动：彻底清理状态后阻塞初始化芯片寄存器并重置 EKF，失败则每 1 s 重试。 */
            StopStreaming();
            xQueueReset(sample_queue);
            task_state.initialized = 0;
            task_state.online = 0;
            task_state.gyro_timestamp_us = 0;
            task_state.accel_timestamp_us = 0;
            task_state.heater_enabled = 0;
            prev_gyro_cal_us = 0;
            has_prev_yaw = false;
            memset(task_state.gyro_cal_rad_s, 0, sizeof(task_state.gyro_cal_rad_s));
            memset(task_state.angular_accel_rad_s2, 0, sizeof(task_state.angular_accel_rad_s2));
            task_state.add_yaw_rad = 0.0f;
            CommitState();
            accel.Set_Heater_Enable(false);
            if (!accel.Init(false) || !gyro.Init())
            {
                ++task_state.init_failures;
                CommitState();
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            BSP_BMI088.Init();
            last_temperature = 0;
            last_heater_tick = NowUs();
            stream_started = last_heater_tick;
            task_state.initialized = 1;
            StartStreaming();
        }

        /* 数据驱动阻塞等待新采样；正常每 0.5 ms 唤醒一次，1 ms 超时仅作断线看门狗兜底。 */
        Sample sample;
        uint64_t calculating_begin = 0;
        if (xQueueReceive(sample_queue, &sample, pdMS_TO_TICKS(1)) == pdPASS)
        {
            calculating_begin = NowUs();
            ProcessSample(sample, last_temperature);
        }

        const uint64_t now = NowUs();
        ProcessCalibrationCommand(now);
        /* 在任务侧补踢空闲状态的挂起传输，并检查单笔 DMA 是否超过 2 ms 或任一传感器断流超过 100 ms。 */
        const uint32_t interrupt_mask = __get_PRIMASK();
        __disable_irq();
        const bool timed_out = TransferTimedOut(NowUs());
        KickTransfer();
        __set_PRIMASK(interrupt_mask);
        const uint64_t gyro_reference = task_state.gyro_timestamp_us ? task_state.gyro_timestamp_us : stream_started;
        const uint64_t accel_reference = task_state.accel_timestamp_us ? task_state.accel_timestamp_us : stream_started;
        if (timed_out || now - gyro_reference > 100000 || now - accel_reference > 100000)
        {
            taskENTER_CRITICAL();
            ++transfer_errors;
            taskEXIT_CRITICAL();
            StopStreaming();
            task_state.online = 0;
            task_state.heater_enabled = 0;
            CommitState();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        /* 恒温(50 +/- 0.5 C)且数据健康时推进静态校准与 250 ms 在线静止零偏追踪(ZUPT)。 */
        accel.Set_Heater_Enable(g_bmi088_heater_enable != 0);
        const bool temperature_fresh = last_temperature != 0 && now - last_temperature < 512000;
        float voltage;
        const bool voltage_ok = BMI088_IO_GetSupplyVoltage(&voltage);
        const bool thermal_ok = temperature_fresh && voltage_ok && g_bmi088_heater_enable != 0 &&
            fabsf(accel.Get_Now_Temperature() - BMI088_HEATER_TARGET_C) <= 0.5f;
        const bool data_ok = streaming && task_state.gyro_timestamp_us != 0 && task_state.accel_timestamp_us != 0 &&
            now - task_state.gyro_timestamp_us < 5000 && now - task_state.accel_timestamp_us < 5000 &&
            transfer_errors == calibration_errors && sample_overruns == calibration_overruns;
        calibration.Poll(now, thermal_ok, data_ok);
        ApplyCalibrationBias();
#if BMI088_USE_ONLINE_ZUPT
        {
            const auto cur_bias_mat = BSP_BMI088.Get_Gyro_Bias();
            const float cur_bias[3] = {cur_bias_mat[0][0], cur_bias_mat[1][0], cur_bias_mat[2][0]};
            float next_bias[3] = {};
            if (online_zupt.Poll(now, thermal_ok && data_ok && !calibration.Is_Busy(), cur_bias, next_bias))
            {
                BSP_BMI088.Set_Gyro_Bias(next_bias);
            }
        }
#endif
        /* 每 128 ms 执行一次加热 PID 更新，并异步请求下一帧温度读数。 */
        if (!temperature_fresh || !voltage_ok) BMI088_IO_SetHeaterDuty(0);
        if (now - last_heater_tick >= 128000)
        {
            last_heater_tick = now;
            accel.Update_Heater(temperature_fresh);
            RequestTemperature(now);
        }
        Publish(now, calculating_begin, thermal_ok);
    }
}

extern "C" void vofa_sendN(const float *data, uint8_t count);

/* 供 defaultTask 周期调用：打包 BMI088 与 HI12 共 34 通道数据按 JustFloat 格式经 USB 发送至 VOFA。 */
void BMI088_USB_Send(void)
{
    BMI088_State state;
    HI12_USB_Snapshot hi12 = {0};
    BMI088_GetState(&state);
    HI12_USB_GetSnapshot(&hi12);
    const float rad_to_deg = 57.29577951308232f;
    /* Fixed channel order is documented in docs/bmi088_usb.md. */
    const float channels[34] = {
        state.euler_rad[0] * rad_to_deg, /* Yaw, Pitch, Roll (deg). */
        state.euler_rad[1] * rad_to_deg,
        state.euler_rad[2] * rad_to_deg,
        state.gyro_rad_s[0] * rad_to_deg, /* X, Y, Z (deg/s). */
        state.gyro_rad_s[1] * rad_to_deg,
        state.gyro_rad_s[2] * rad_to_deg,
        state.accel_mps2[0],            /* X, Y, Z (m/s^2), including gravity. */
        state.accel_mps2[1],
        state.accel_mps2[2],
        state.temperature_c,
        state.supply_voltage_v,
        (float)state.online,
        (float)state.gyro_timestamp_us * 1.0e-6f,
        (float)state.accel_timestamp_us * 1.0e-6f,
        state.quaternion[0],            /* w, x, y, z. */
        state.quaternion[1],
        state.quaternion[2],
        state.quaternion[3],
        (float)state.voltage_valid,
        (float)state.heater_enabled,
        (float)state.gyro_samples,
        (float)state.accel_samples,
        (float)state.transfer_errors,
        (float)state.sample_overruns,
        (float)state.stale_samples,
        (float)state.init_failures,
        (float)state.calculating_time_us,
        (float)state.calibration_state,
        (float)state.calibration_progress,
        state.calibration_drift_deg_min,
        hi12.yaw_deg,
        hi12.pitch_deg,
        hi12.roll_deg,
        hi12.gyro_z_deg_s
    };
    vofa_sendN(channels, 34);
}
