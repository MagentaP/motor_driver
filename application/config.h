#pragma once

#include <stdint.h>

enum
{
    NORMAL,
    ID_CONFLICT,
    TIMEOUT
};

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Config
{
    uint8_t mode;
    uint8_t id;
    uint8_t feedback_interval;
    uint8_t motor_type; // 0 - with enc, 1 - without enc
} Config;

void getConfig(Config* config_out);

#ifdef __cplusplus
}
#endif
