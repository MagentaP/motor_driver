#pragma once

#include "config.h"
#include "bsp_can.h"

#ifdef __cplusplus
extern "C" {
#endif
void initConductor();
void updateConductor(uint8_t stamp);
#ifdef __cplusplus
}
#endif
