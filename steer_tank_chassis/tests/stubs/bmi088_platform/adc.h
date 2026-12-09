#pragma once
#include "platform.h"

#define HAL_ADC_STATE_ERROR_DMA 0x10U
#define HAL_ADC_STATE_ERROR_INTERNAL 0x20U
struct ADC_HandleTypeDef { DMA_HandleTypeDef *DMA_Handle; uint32_t State = 0; };
extern ADC_HandleTypeDef hadc1;
#define ADC_CALIB_OFFSET 0U
#define ADC_SINGLE_ENDED 0U
uint32_t HAL_GetTick();
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *, uint32_t *, uint32_t);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_DeInit(ADC_HandleTypeDef *);
void MX_ADC1_Init();
