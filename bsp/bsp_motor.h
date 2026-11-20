#pragma once

#include "stm32f1xx_hal.h"
#include "tim.h"


/* 物理参数定义 */
#define ENCODER_PPR             11.0f    
#define ENCODER_MULTIPLIER      4.0f     
#define TWO_PI                  (3.1415926535f * 2.0f)
#define MAX_OMEGA               50.0f
/* 转子转一圈对应的总脉冲数 */
#define PULSES_PER_PEV(ratio)    (ENCODER_PPR * ENCODER_MULTIPLIER * (ratio))

/* 脉冲增量转输出轴 Rad/s 的转换系数: (1000 / dt_ms) / PulsesPerRev * 2 * PI */
#define TO_OMEGA(dt, ratio)             (1000.0f * TWO_PI / PULSES_PER_PEV(ratio) / (dt))

typedef struct {
    TIM_HandleTypeDef* htim_;
    uint32_t channel_in1_;
    uint32_t channel_in2_;
    int32_t current_speed_;
} MotorHandleType;

#ifdef __cplusplus
extern "C" {
#endif

void bspMotorInit();
void bspMotorSetSpeed(uint8_t motor_id, int8_t speed, uint8_t decay_mask, uint8_t motor_type);
void bspMotorSetOffline(uint8_t motor_id, uint8_t motor_type);

#ifdef __cplusplus
}
#endif
