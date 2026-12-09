#pragma once
#include <cstdint>
typedef int BaseType_t;
typedef unsigned TickType_t;
#define pdFALSE 0
#define pdPASS 1
#define pdMS_TO_TICKS(value) (value)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define portYIELD_FROM_ISR(value) ((void)(value))
