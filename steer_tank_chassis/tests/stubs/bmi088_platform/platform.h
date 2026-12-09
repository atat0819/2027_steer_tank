#pragma once
#include <cstdint>

struct GPIO_TypeDef {};
struct TIM_TypeDef { uint32_t CNT = 0; uint32_t CCR4 = 0; };
struct TIM_HandleTypeDef { TIM_TypeDef *Instance; };
enum HAL_DMA_StateTypeDef { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY, HAL_DMA_STATE_ERROR };
enum HAL_SPI_StateTypeDef { HAL_SPI_STATE_READY, HAL_SPI_STATE_BUSY };
struct DMA_HandleTypeDef { HAL_DMA_StateTypeDef State = HAL_DMA_STATE_READY; };
struct SPI_HandleTypeDef { DMA_HandleTypeDef *hdmarx; DMA_HandleTypeDef *hdmatx; };
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
extern GPIO_TypeDef gpio_c;
extern TIM_TypeDef timer2;
extern TIM_HandleTypeDef htim2, htim3;
extern SPI_HandleTypeDef hspi2;
extern uint32_t irq_mask;
#define GPIOC (&gpio_c)
#define TIM2 (&timer2)
#define GPIO_PIN_0 1U
#define GPIO_PIN_3 8U
#define GPIO_PIN_10 1024U
#define GPIO_PIN_12 4096U
#define TIM_CHANNEL_4 4U
#define __HAL_TIM_SET_COMPARE(timer, channel, compare) ((timer)->Instance->CCR4 = (compare))
inline uint32_t __get_PRIMASK() { return irq_mask; }
inline void __disable_irq() { irq_mask = 1; }
inline void __set_PRIMASK(uint32_t value) { irq_mask = value; }
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *);
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *);
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
