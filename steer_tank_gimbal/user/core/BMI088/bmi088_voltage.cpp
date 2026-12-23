#include "bmi088_config.h"
#include "adc.h"
#include "FreeRTOS.h"

namespace {
// Half/full callbacks read only the completed half while DMA writes the other.
// Current firmware enables I-cache only. Link map must place this in AXI SRAM.
alignas(32) uint16_t voltage_dma[64];
volatile bool running;
volatile bool have_sample;
volatile bool sample_valid;
volatile uint16_t latest_raw;
volatile float latest_voltage;
volatile uint32_t last_update_ms;
uint32_t last_attempt_ms;
bool attempted;

void CompleteHalf(unsigned offset)
{
    if (!running) return;
    uint32_t sum = 0;
    for (unsigned i = 0; i < 32; ++i) sum += voltage_dma[offset + i];
    const uint16_t raw = static_cast<uint16_t>((sum + 16U) / 32U);
    const float voltage = raw / 65536.0f * BMI088_SUPPLY_ADC_REFERENCE_V * BMI088_SUPPLY_DIVIDER_RATIO;
    latest_raw = raw;
    latest_voltage = voltage;
    last_update_ms = HAL_GetTick();
    sample_valid = raw != 65535 && voltage >= 1.0f;
    have_sample = true;
    if (!sample_valid) BMI088_IO_SetHeaterDuty(0);
}
}

bool BMI088_Voltage_Start()
{
    const uint32_t mask = portSET_INTERRUPT_MASK_FROM_ISR();
    running = false;
    have_sample = false;
    sample_valid = false;
    last_attempt_ms = HAL_GetTick();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    BMI088_IO_SetHeaterDuty(0);
    const bool stop_previous = attempted;
    attempted = true;
    if (stop_previous)
    {
        // H7 Stop/Calibration/Start preserve ERROR_DMA/ERROR_INTERNAL. Full
        // deinit/init also restores an ERROR DMA handle and the channel setup.
        (void)HAL_ADC_Stop_DMA(&hadc1);
        if (HAL_ADC_DeInit(&hadc1) != HAL_OK) return false;
        MX_ADC1_Init();
    }
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) return false;
    running = true;
    if (HAL_ADC_Start_DMA(&hadc1, reinterpret_cast<uint32_t *>(voltage_dma), 64) != HAL_OK)
    {
        running = false;
        return false;
    }
    return running;
}

bool BMI088_Voltage_Read(float *voltage_v, uint16_t *adc_raw)
{
    const uint32_t mask = portSET_INTERRUPT_MASK_FROM_ISR();
    if (voltage_v) *voltage_v = latest_voltage;
    if (adc_raw) *adc_raw = latest_raw;
    const bool valid = running && have_sample && sample_valid &&
        static_cast<uint32_t>(HAL_GetTick() - last_update_ms) <= 250U;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    return valid;
}

void BMI088_Voltage_Poll()
{
    const uint32_t mask = portSET_INTERRUPT_MASK_FROM_ISR();
    const uint32_t now = HAL_GetTick();
    const uint32_t reference = have_sample ? last_update_ms : last_attempt_ms;
    const bool stale = running && static_cast<uint32_t>(now - reference) > 250U;
    if (stale)
    {
        running = false;
        sample_valid = false;
    }
    const bool retry = !running && static_cast<uint32_t>(now - last_attempt_ms) >= 1000U;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    if (stale) BMI088_IO_SetHeaterDuty(0);
    if (retry) BMI088_Voltage_Start();
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *handle)
{
    if (handle == &hadc1) CompleteHalf(0);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *handle)
{
    if (handle == &hadc1) CompleteHalf(32);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *handle)
{
    if (handle != &hadc1) return;
    running = false;
    sample_valid = false;
    BMI088_IO_SetHeaterDuty(0);
}
