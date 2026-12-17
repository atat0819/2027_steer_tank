// Execute the actual IRQ/transport code against a deterministic HAL/queue model.
#include "../RtosTask/imu_task.cpp"
#include "../user/core/BSP/BMI088/bmi088_interface.h"
#include <cassert>

GPIO_TypeDef gpio_c;
TIM_TypeDef timer2, timer3;
TIM_HandleTypeDef htim2{&timer2}, htim3{&timer3};
DMA_HandleTypeDef rx_dma, tx_dma;
SPI_HandleTypeDef hspi2{&rx_dma, &tx_dma};
uint32_t irq_mask;
namespace {
uint8_t *dma_rx;
uint8_t last_command;
uint16_t dma_length;
HAL_StatusTypeDef dma_result = HAL_OK;
unsigned abort_count;
bool voltage_available = true;
float sampled_supply_voltage = 25.2f;
uint16_t sampled_supply_raw = 45500;
}
bool BMI088_Voltage_Start() { return true; }
void BMI088_Voltage_Poll() {}
extern "C" void vofa_sendN(const float *, uint8_t) {}
extern "C" void HI12_USB_GetSnapshot(HI12_USB_Snapshot *) {}
bool BMI088_Voltage_Read(float *voltage, uint16_t *raw)
{
    if (voltage) *voltage = sampled_supply_voltage;
    if (raw) *raw = sampled_supply_raw;
    return voltage_available;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState) {}
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *, uint8_t *tx, uint8_t *rx, uint16_t length)
{
    last_command = tx[0]; dma_rx = rx; dma_length = length;
    return dma_result;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t, uint32_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *)
{
    assert(timer3.CCR4 == 0); // Fault shutdown must precede this blocking operation.
    ++abort_count;
    return HAL_OK;
}
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *dma) { return dma->State; }
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *dma) { dma->State = HAL_DMA_STATE_READY; return HAL_OK; }
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *) { return HAL_SPI_STATE_READY; }
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *) { return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t) { return HAL_OK; }
void vTaskDelay(unsigned) {}
void vTaskDelete(void *) {}
QueueHandle_t xQueueCreate(unsigned capacity, unsigned item_size) { return new FakeQueue{capacity, item_size, {}}; }
BaseType_t xQueueReset(QueueHandle_t q) { q->items.clear(); return pdPASS; }
BaseType_t xQueueReceive(QueueHandle_t q, void *out, unsigned)
{
    if (q->items.empty()) return pdFALSE;
    memcpy(out, q->items.front().data(), q->item_size);
    q->items.pop_front(); return pdPASS;
}
BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *sample, BaseType_t *)
{
    if (q->items.size() == q->capacity) return pdFALSE;
    const auto bytes = static_cast<const uint8_t *>(sample);
    q->items.emplace_back(bytes, bytes + q->item_size);
    return pdPASS;
}

int main()
{
    clock_previous = 0; clock_epoch = 0;
    timer2.CNT = 0xfffffff0U;
    const uint64_t before = NowUs();
    timer2.CNT = 0x20;
    assert(NowUs() - before == 48);
    assert(irq_mask == 0);
    clock_previous = 0; clock_epoch = 0;

    active_kind = Gyro;
    transfer_start_us = 2000;
    assert(!TransferTimedOut(1999)); // DRDY can start DMA after a task's old time snapshot.
    assert(!TransferTimedOut(4000));
    assert(TransferTimedOut(4001));
    active_kind = None;
    assert(!TransferTimedOut(5000));

    sample_queue = xQueueCreate(8, sizeof(Sample));
    streaming = true;
    timer2.CNT = 500;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_10);
    assert(last_command == 0x92 && dma_length == 8);
    timer2.CNT = 510;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_12);
    timer2.CNT = 625;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_10);
    const uint8_t first_accel[] = {1,2,3,4,5,6};
    memcpy(dma_rx + 2, first_accel, 6);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(last_command == 0x82 && dma_length == 7);
    const uint8_t first_gyro[] = {7,8,9,10,11,12};
    memcpy(dma_rx + 1, first_gyro, 6);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(last_command == 0x92);
    memset(dma_rx + 2, 42, 6);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    Sample sample;
    assert(xQueueReceive(sample_queue, &sample, 0));
    assert(sample.kind == Accel && sample.timestamp_us == 500);
    assert(memcmp(sample.bytes, first_accel, 6) == 0);
    assert(xQueueReceive(sample_queue, &sample, 0));
    assert(sample.kind == Gyro && sample.timestamp_us == 510);
    assert(memcmp(sample.bytes, first_gyro, 6) == 0);
    assert(xQueueReceive(sample_queue, &sample, 0));
    assert(sample.kind == Accel && sample.timestamp_us == 625 && sample.bytes[0] == 42);

    RequestTemperature(700);
    assert(last_command == 0xa2 && dma_length == 4);
    dma_rx[2] = 0xff; dma_rx[3] = 0xe0;
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(xQueueReceive(sample_queue, &sample, 0));
    assert(sample.kind == Temperature && sample.timestamp_us == 700 && sample.bytes[0] == 0xff);

    // On H7, EOT can run before the TX-DMA completion IRQ clears its BUSY state.
    timer2.CNT = 800;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_10);
    timer2.CNT = 900;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_12);
    tx_dma.State = HAL_DMA_STATE_BUSY;
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(streaming && active_kind == None && pending[Gyro]);
    tx_dma.State = HAL_DMA_STATE_READY;
    KickTransfer();
    assert(active_kind == Gyro);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    xQueueReset(sample_queue);

    sample_queue->capacity = 0;
    timer2.CNT = 1000;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_12);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    CommitState();
    assert(g_bmi088_state.sample_overruns == 1);
    sample_queue->capacity = 8;

    g_bmi088_heater_enable = 1;
    BMI088_IO_SetHeaterDuty(1000);
    assert(timer3.CCR4 == 1000);
    voltage_available = false;
    BMI088_IO_SetHeaterDuty(1000);
    assert(timer3.CCR4 == 0); // ADC invalidation blocks even a resumed heater task.
    voltage_available = true;
    BMI088_IO_SetHeaterDuty(1000);
    HAL_SPI_ErrorCallback(&hspi2);
    assert(!streaming && timer3.CCR4 == 0);
    BMI088_IO_SetHeaterDuty(1000);
    assert(timer3.CCR4 == 0); // A resumed task cannot re-enable heat after IRQ failure.
    tx_dma.State = HAL_DMA_STATE_BUSY; // SPI error can clear request bits before abort.
    StopStreaming();
    assert(abort_count == 1 && active_kind == None);
    assert(tx_dma.State == HAL_DMA_STATE_READY && rx_dma.State == HAL_DMA_STATE_READY);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(sample_queue->items.empty()); // A late completion cannot publish aborted data.

    StartStreaming();
    assert(streaming && active_kind == Accel && dma_length == 8);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(active_kind == Gyro);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(active_kind == Temperature);
    HAL_SPI_TxRxCpltCallback(&hspi2);
    assert(active_kind == None && sample_queue->items.size() == 3);
    xQueueReset(sample_queue);
    StopStreaming();

    dma_result = HAL_BUSY;
    streaming = true;
    timer2.CNT = 1500;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_10);
    assert(!streaming && active_kind == None && timer3.CCR4 == 0);

    streaming = true;
    BSP_BMI088.Init();
    const float gravity[] = {0, 0, 9.80665f};
    const float stopped[] = {0, 0, 0};
    const float rotating[] = {1, 0, 0};
    timer2.CNT = 2000;
    BSP_BMI088.Push_Accel(gravity, 2000);
    BSP_BMI088.Push_Gyro(stopped, 2000);
    task_state.gyro_timestamp_us = task_state.accel_timestamp_us = 2000;
    task_state.initialized = 1;
    Publish(2000, 0);
    timer2.CNT = 2500;
    BSP_BMI088.Push_Gyro(rotating, 2500);
    task_state.gyro_timestamp_us = 2500;
    task_state.gyro_rad_s[0] = 1;
    BMI088_State snapshot;
    assert(BMI088_GetState(&snapshot));
    assert(snapshot.gyro_timestamp_us == 2000 && snapshot.gyro_rad_s[0] == 0);
    Publish(2500, 0);
    assert(BMI088_GetState(&snapshot));
    assert(snapshot.gyro_timestamp_us == 2500 && snapshot.gyro_rad_s[0] == 1);
    Sample zero_accel = {};
    zero_accel.kind = Accel;
    zero_accel.timestamp_us = 3000;
    uint64_t last_temperature = 0;
    timer2.CNT = 3000;
    ProcessSample(zero_accel, last_temperature);
    Publish(3000, 0);
    assert(BMI088_GetState(&snapshot));
    assert(snapshot.accel_timestamp_us == 3000 && snapshot.accel_mps2[2] == 0);
    sampled_supply_voltage = 18.15f;
    sampled_supply_raw = 32768;
    assert(BMI088_GetState(&snapshot)); // No Publish call: ADC updates independently.
    assert(snapshot.voltage_valid && snapshot.supply_voltage_v == 18.15f && snapshot.supply_adc_raw == 32768);
    BMI088_IO_SetHeaterDuty(1000);
    assert(timer3.CCR4 == 1000);
    StopStreaming();
    assert(timer3.CCR4 == 0 && !streaming);
    // Telemetry getters cannot consume commands or modify filter calibration.
    g_bmi088_calibration_command = 1;
    BMI088_GetState(&snapshot);
    assert(g_bmi088_calibration_command == 1);
    const auto previous_bias = BSP_BMI088.Get_Gyro_Bias();
    ProcessCalibrationCommand(10000000);
    assert(g_bmi088_calibration_command == 0 && calibration.Get_State() == BMI088_CAL_WAIT_TEMPERATURE);
    calibration.Poll(10000000, true, true);
    calibration.Add_Accel(gravity, 19999375); // The real task keeps receiving during warm-up.
    calibration.Poll(20000000, true, true);
    const float fit_bias[3] = {0.004f, -0.003f, 0.001f};
    uint64_t next_accel = 20000000;
    for (uint64_t t = 20000000; t <= 80000000; t += 500)
    {
        while (next_accel <= t) { calibration.Add_Accel(gravity, next_accel); next_accel += 625; }
        calibration.Add_Gyro(fit_bias, t);
        ApplyCalibrationBias();
    }
    assert(calibration.Get_State() == BMI088_CAL_VALIDATE);
    for (unsigned i=0; i<3; ++i) assert(std::fabs(BSP_BMI088.Get_Gyro_Bias()[i][0] - fit_bias[i]) < 1e-7f);
    g_bmi088_calibration_command = 2;
    ProcessCalibrationCommand(80000500);
    assert(calibration.Get_State() == BMI088_CAL_CANCELLED);
    for (unsigned i=0; i<3; ++i) assert(std::fabs(BSP_BMI088.Get_Gyro_Bias()[i][0] - previous_bias[i][0]) < 1e-7f);
    Publish(80000500, 0);
    BMI088_GetState(&snapshot);
    assert(snapshot.calibration_state == BMI088_CAL_CANCELLED);
    for (unsigned i=0; i<3; ++i) assert(snapshot.gyro_bias_rad_s[i] == previous_bias[i][0]);
    // A transport fault after the first Poll must still abort before final publication.
    g_bmi088_calibration_command = 1;
    ProcessCalibrationCommand(90000000);
    calibration.Poll(90000000,true,true);
    calibration.Add_Accel(gravity,99999375);
    calibration.Poll(100000000,true,true);
    next_accel = 100000000;
    for (uint64_t t=100000000;t<=160000000;t+=500)
    {
        while(next_accel<=t) { calibration.Add_Accel(gravity,next_accel);next_accel+=625; }
        calibration.Add_Gyro(fit_bias,t);
        ApplyCalibrationBias();
    }
    assert(calibration.Get_State()==BMI088_CAL_VALIDATE);
    streaming = true;
    task_state.gyro_timestamp_us = task_state.accel_timestamp_us = 160000000;
    calibration.Poll(160000000,true,true);
    ++transfer_errors;
    Publish(160000000,0,true);
    assert(calibration.Get_State()==BMI088_CAL_DATA_FAILED);
    for(unsigned i=0;i<3;++i) assert(BSP_BMI088.Get_Gyro_Bias()[i][0]==previous_bias[i][0]);

    // Sensor recovery must roll back an already applied candidate too.
    g_bmi088_calibration_command = 1;
    ProcessCalibrationCommand(170000000);
    calibration.Poll(170000000,true,true);
    calibration.Add_Accel(gravity,179999375);
    calibration.Poll(180000000,true,true);
    next_accel=180000000;
    for(uint64_t t=180000000;t<=240000000;t+=500)
    {
        while(next_accel<=t) { calibration.Add_Accel(gravity,next_accel);next_accel+=625; }
        calibration.Add_Gyro(fit_bias,t);
        ApplyCalibrationBias();
    }
    assert(calibration.Get_State()==BMI088_CAL_VALIDATE);
    StopStreaming();
    CommitState(); // Fault status/bias must be available even without another Publish.
    BMI088_GetState(&snapshot);
    assert(snapshot.calibration_state==BMI088_CAL_DATA_FAILED);
    for(unsigned i=0;i<3;++i) assert(snapshot.gyro_bias_rad_s[i]==previous_bias[i][0]);

    // Derived state & minimal interface regression: calibrated gyro, angular accel, and multi-turn yaw.
    BSP_BMI088.Init();
    prev_gyro_cal_us = 0;
    has_prev_yaw = false;
    memset(task_state.gyro_cal_rad_s, 0, sizeof(task_state.gyro_cal_rad_s));
    memset(task_state.angular_accel_rad_s2, 0, sizeof(task_state.angular_accel_rad_s2));
    task_state.add_yaw_rad = 0.0f;

    const float test_bias[3] = {0.01f, -0.02f, 0.03f};
    const float test_scale[3] = {1.0f, 1.0f, 0.98f};
    assert(BSP_BMI088.Set_Gyro_Bias(test_bias));
    assert(BSP_BMI088.Set_Gyro_Scale(test_scale));

    auto pack_int16 = [](uint8_t out[6], int16_t x, int16_t y, int16_t z) {
        out[0] = static_cast<uint8_t>(x & 0xff);
        out[1] = static_cast<uint8_t>((x >> 8) & 0xff);
        out[2] = static_cast<uint8_t>(y & 0xff);
        out[3] = static_cast<uint8_t>((y >> 8) & 0xff);
        out[4] = static_cast<uint8_t>(z & 0xff);
        out[5] = static_cast<uint8_t>((z >> 8) & 0xff);
    };

    const uint64_t base_t = 300000000ULL;
    uint64_t dummy_temp = 0;
    Sample acc_sample{};
    acc_sample.kind = Accel;
    acc_sample.timestamp_us = base_t;
    pack_int16(acc_sample.bytes, 0, 0, 1365); // ~+9.806 m/s^2
    ProcessSample(acc_sample, dummy_temp);

    const float gyro_lsb_per_rad_s = 32768.0f / (2000.0f * 0.017453292519943295f);
    for (unsigned step = 0; step <= 300; ++step)
    {
        const uint64_t t = base_t + static_cast<uint64_t>(step) * 500ULL;
        if (step > 0 && (step % 20U) == 0U)
        {
            acc_sample.timestamp_us = t;
            ProcessSample(acc_sample, dummy_temp);
        }
        const float raw_z = test_bias[2] + (10.0f * (static_cast<float>(step) * 0.0005f)) / test_scale[2];
        Sample gyro_sample{};
        gyro_sample.kind = Gyro;
        gyro_sample.timestamp_us = t;
        pack_int16(gyro_sample.bytes, 0, 0, static_cast<int16_t>(lroundf(raw_z * gyro_lsb_per_rad_s)));
        ProcessSample(gyro_sample, dummy_temp);
    }

    const uint64_t publish_t = base_t + 150000ULL;
    timer2.CNT = static_cast<uint32_t>(publish_t & 0xffffffffULL);
    clock_epoch = publish_t & ~0xffffffffULL;
    clock_previous = timer2.CNT;
    streaming = true;
    Publish(publish_t, 0);

    BMI088_Data ext_data{};
    assert(BMI088_GetData(&ext_data) == 1U);
    assert(BMI088_GetState(&snapshot) == 1U);
    const float expected_cal_z = (snapshot.gyro_rad_s[2] - test_bias[2]) * test_scale[2];
    assert(std::fabs(BMI088_GetGyroRadS(2U) - expected_cal_z) < 1e-6f);
    assert(std::fabs(ext_data.gyro_rad_s[2] - expected_cal_z) < 1e-6f);
    assert(std::fabs(BMI088_GetAngAccRadS2(2U) - 10.0f) < 0.3f);
    assert(std::fabs(BMI088_GetAngAccRadS2(0U)) < 1e-4f);
    assert(std::fabs(BMI088_GetAccG(2U) - 1.0f) < 0.01f);

    // Gap > 100 ms must zero angular_accel_rad_s2.
    const float zero_cal[3] = {0.0f, 0.0f, 0.3f};
    UpdateAngularAccel(zero_cal, publish_t + 150000ULL);
    assert(task_state.angular_accel_rad_s2[2] == 0.0f);

    // End-to-end multi-turn Yaw unwrap through real EKF + Publish() across +pi -> -pi.
    const float spin_raw_z = test_bias[2] + 4.0f / test_scale[2];
    const int16_t spin_counts = static_cast<int16_t>(lroundf(spin_raw_z * gyro_lsb_per_rad_s));
    for (unsigned step = 1; step <= 200; ++step)
    {
        const uint64_t t = publish_t + static_cast<uint64_t>(step) * 5000ULL;
        if ((step % 4U) == 0U)
        {
            acc_sample.timestamp_us = t;
            ProcessSample(acc_sample, dummy_temp);
        }
        Sample gyro_sample{};
        gyro_sample.kind = Gyro;
        gyro_sample.timestamp_us = t;
        pack_int16(gyro_sample.bytes, 0, 0, spin_counts);
        ProcessSample(gyro_sample, dummy_temp);
        if ((step % 20U) == 0U)
        {
            timer2.CNT = static_cast<uint32_t>(t & 0xffffffffULL);
            clock_epoch = t & ~0xffffffffULL;
            clock_previous = timer2.CNT;
            Publish(t, 0);
        }
    }
    assert(BMI088_GetYawRad() < 0.0f);
    assert(BMI088_GetAddYawRad() > 3.5f);
    delete sample_queue;
}
