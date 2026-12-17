#pragma once
#include <stdint.h>

/* USB 回调与任务入口，实现在 vision/vision_communication.cpp。 */

#ifdef __cplusplus
extern "C" {
#endif
void ChassisVision_ParseUsb(const uint8_t *data, uint32_t size);
void ChassisVision_SendUsb(void);
#ifdef __cplusplus
}
#endif
