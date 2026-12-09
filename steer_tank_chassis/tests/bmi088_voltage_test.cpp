// Exercise real ADC lifecycle/conversion code with deterministic HAL DMA events.
#include "../user/core/BSP/BMI088/bmi088_voltage.cpp"
#include <cassert>
#include <cmath>
#include <algorithm>

DMA_HandleTypeDef adc_dma;
ADC_HandleTypeDef hadc1{&adc_dma};
uint32_t irq_mask;
namespace {
uint32_t tick;
uint16_t *dma_destination;
unsigned dma_length;
unsigned starts;
unsigned stops;
unsigned calibrations;
unsigned reinitializations;
uint16_t duty;
HAL_StatusTypeDef calibration_status = HAL_OK;
HAL_StatusTypeDef start_status = HAL_OK;
}
uint32_t HAL_GetTick() { return tick; }
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *, uint32_t, uint32_t)
{
    ++calibrations;
    if (calibration_status != HAL_OK) hadc1.State |= HAL_ADC_STATE_ERROR_INTERNAL;
    return calibration_status; // Like owning HAL: success does not clear prior error bits.
}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *, uint32_t *destination, uint32_t length)
{
    dma_destination = reinterpret_cast<uint16_t *>(destination);
    dma_length = length;
    ++starts;
    return start_status;
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *)
{ assert(duty == 0); ++stops; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_DeInit(ADC_HandleTypeDef *)
{ assert(duty == 0); hadc1.State = 0; return HAL_OK; }
void MX_ADC1_Init()
{ ++reinitializations; hadc1.State = 0; adc_dma.State = HAL_DMA_STATE_READY; }
void BMI088_IO_SetHeaterDuty(uint16_t value) { duty = value; }

int main()
{
    assert(BMI088_Voltage_Start());
    assert(calibrations == 1 && starts == 1 && dma_length == 64);
    float voltage;
    uint16_t raw;
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    std::fill(dma_destination, dma_destination + 32, 32768);
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));
    assert(raw == 32768 && std::fabs(voltage - 18.15f) < 1e-4f);
    std::fill(dma_destination + 32, dma_destination + 64, 49152);
    tick = 1;
    HAL_ADC_ConvCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));
    assert(raw == 49152 && std::fabs(voltage - 27.225f) < 1e-4f);

    duty = 1000;
    std::fill(dma_destination, dma_destination + 32, 0);
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(!BMI088_Voltage_Read(&voltage, &raw) && raw == 0 && duty == 0);
    std::fill(dma_destination, dma_destination + 32, 65535);
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(!BMI088_Voltage_Read(&voltage, &raw) && duty == 0);
    std::fill(dma_destination, dma_destination + 32, 32768);
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));
    tick = 252;
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    duty = 1000;
    BMI088_Voltage_Poll();
    assert(duty == 0);
    tick = 1000;
    BMI088_Voltage_Poll();
    assert(starts == 2 && stops == 1);
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));

    duty = 1000;
    hadc1.State |= HAL_ADC_STATE_ERROR_DMA;
    adc_dma.State = HAL_DMA_STATE_ERROR;
    HAL_ADC_ErrorCallback(&hadc1);
    assert(duty == 0 && !BMI088_Voltage_Read(&voltage, &raw));
    HAL_ADC_ConvCpltCallback(&hadc1); // Late completion after error cannot restore validity.
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    tick = 2000;
    BMI088_Voltage_Poll();
    assert(starts == 3);
    assert(hadc1.State == 0 && adc_dma.State == HAL_DMA_STATE_READY && reinitializations >= 2);
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));

    tick = 0xfffffff0U;
    HAL_ADC_ConvHalfCpltCallback(&hadc1);
    tick = 0x20;
    assert(BMI088_Voltage_Read(&voltage, &raw)); // HAL tick rollover, 48 ms old.
    tick = 0x200;
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    calibration_status = HAL_ERROR;
    assert(!BMI088_Voltage_Start());
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    calibration_status = HAL_OK;
    start_status = HAL_ERROR;
    assert(!BMI088_Voltage_Start());
    assert(!BMI088_Voltage_Read(&voltage, &raw));
    start_status = HAL_OK;
    assert(BMI088_Voltage_Start());
    assert(hadc1.State == 0);
    HAL_ADC_ConvCpltCallback(&hadc1);
    assert(BMI088_Voltage_Read(&voltage, &raw));
}
