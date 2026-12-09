#include "imu_task.hpp"
#include "BSP/BMI088/bsp_bmi088.h"
#include "BSP/BMI088/Accel/bsp_bmi088_accel.h"
#include "BSP/BMI088/Gyro/bsp_bmi088_gyro.h"
#include "BSP/BMI088/bmi088_config.h"
#include "BSP/BMI088/bmi088_io.h"
#include "BSP/BMI088/bmi088_voltage.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "spi.h"
#include "tim.h"
#include <string.h>
#include <math.h>

volatile uint8_t g_bmi088_heater_enable = BMI088_HEATER_DEFAULT_ENABLE;
volatile uint8_t g_bmi088_calibration_command = 0;
volatile BMI088_State g_bmi088_state = {};

namespace {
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
uint32_t calibration_errors, calibration_overruns;
BMI088_State task_state = {};
volatile uint32_t transfer_errors;
volatile uint32_t sample_overruns;
QueueHandle_t sample_queue;
volatile bool streaming;
volatile SampleKind active_kind = None;
uint64_t active_timestamp;
uint64_t transfer_start_us;
bool pending[4] = {};
uint64_t pending_timestamp[4] = {};
uint32_t clock_previous;
uint64_t clock_epoch;

// Keil places ordinary static data in AXI SRAM (verified in the link map).
// The existing board enables I-cache only; these DMA buffers are line-aligned.
alignas(32) uint8_t spi_tx[32];
alignas(32) uint8_t spi_rx[32];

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

void ApplyCalibrationBias()
{
    float bias[3];
    if (calibration.Take_Bias_Update(bias)) BSP_BMI088.Set_Gyro_Bias(bias);
}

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

void DeselectAll()
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_3, GPIO_PIN_SET);
}

bool TransferTimedOut(uint64_t now)
{
    return active_kind != None && now >= transfer_start_us && now - transfer_start_us > 2000;
}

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

void KickTransfer()
{
    // Called with interrupts masked, or by a non-preempting priority-5 ISR.
    if (!streaming || active_kind != None) return;
    // H7 EOT may precede the TX-DMA IRQ; leave pending requests for the task.
    if (HAL_SPI_GetState(&hspi2) != HAL_SPI_STATE_READY ||
        HAL_DMA_GetState(hspi2.hdmarx) != HAL_DMA_STATE_READY ||
        HAL_DMA_GetState(hspi2.hdmatx) != HAL_DMA_STATE_READY) return;
    SampleKind next = None;
    if (pending[Accel]) next = Accel;
    if (pending[Gyro] && (next == None || pending_timestamp[Gyro] < pending_timestamp[next])) next = Gyro;
    if (next == None && pending[Temperature]) next = Temperature;
    if (next == None) return;

    memset(spi_tx, 0, sizeof(spi_tx));
    const bool is_accel = next != Gyro;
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
        DeselectAll();
        active_kind = None;
        streaming = false; // Task performs recovery; never abort inside this ISR.
        ++transfer_errors;
        BMI088_IO_SetHeaterDuty(0);
    }
}

void StopStreaming()
{
    calibration.Abort(BMI088_CAL_DATA_FAILED);
    ApplyCalibrationBias();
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

void RequestTemperature(uint64_t now)
{
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    pending[Temperature] = true;
    pending_timestamp[Temperature] = now;
    KickTransfer();
    __set_PRIMASK(interrupt_mask);
}

void ProcessSample(const Sample &sample, uint64_t &last_temperature)
{
    if (sample.kind == Accel)
    {
        accel.Decode_Accel(sample.bytes);
        const auto a = accel.Get_Raw_Accel();
        const float xyz[3] = {a[0][0], a[1][0], a[2][0]};
        BSP_BMI088.Push_Accel(xyz, sample.timestamp_us);
        calibration.Add_Accel(xyz, sample.timestamp_us);
        for (unsigned i = 0; i < 3; ++i) task_state.accel_mps2[i] = xyz[i];
        task_state.accel_timestamp_us = sample.timestamp_us;
        ++task_state.accel_samples;
    }
    else if (sample.kind == Gyro)
    {
        gyro.Decode_Gyro(sample.bytes);
        const auto w = gyro.Get_Raw_Gyro();
        const float xyz[3] = {w[0][0], w[1][0], w[2][0]};
        BSP_BMI088.Push_Gyro(xyz, sample.timestamp_us);
        calibration.Add_Gyro(xyz, sample.timestamp_us);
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

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *handle)
{
    if (handle != &hspi2) return;
    DeselectAll();
    streaming = false;
    ++transfer_errors;
    BMI088_IO_SetHeaterDuty(0);
}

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
    BMI088_Voltage_Start(); // Keep voltage measurement active even with heater OFF.
    for (;;)
    {
        BMI088_Voltage_Poll();
        if (!streaming)
        {
            StopStreaming();
            xQueueReset(sample_queue);
            task_state.initialized = 0;
            task_state.online = 0;
            task_state.gyro_timestamp_us = 0;
            task_state.accel_timestamp_us = 0;
            task_state.heater_enabled = 0;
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

        Sample sample;
        uint64_t calculating_begin = 0;
        if (xQueueReceive(sample_queue, &sample, pdMS_TO_TICKS(1)) == pdPASS)
        {
            calculating_begin = NowUs();
            ProcessSample(sample, last_temperature);
        }

        const uint64_t now = NowUs();
        ProcessCalibrationCommand(now);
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
