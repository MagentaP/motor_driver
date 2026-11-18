#pragma once

#include "stm32f1xx_hal.h"
#include <stdint.h>

typedef void (*CanRxCallback)(uint32_t id, const uint8_t* data);

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef bspCanInit(CAN_HandleTypeDef* hcan);
void bspCanTransmit(CAN_HandleTypeDef* hcan, uint32_t id, uint8_t* data);
void bspCanRegisterCallback(CanRxCallback callback);

#ifdef __cplusplus
}
#endif
