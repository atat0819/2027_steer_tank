#pragma once
#include "FreeRTOS.h"
#include <deque>
#include <vector>
struct FakeQueue
{
    unsigned capacity;
    unsigned item_size;
    std::deque<std::vector<uint8_t>> items;
};
typedef FakeQueue *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned, unsigned);
BaseType_t xQueueReset(QueueHandle_t);
BaseType_t xQueueReceive(QueueHandle_t, void *, unsigned);
BaseType_t xQueueSendFromISR(QueueHandle_t, const void *, BaseType_t *);
