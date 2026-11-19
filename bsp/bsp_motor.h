#pragma once

#include "stm32f1xx_hal.h"
#include "tim.h"


/* 物理参数定义 */
#define MOTOR_GEAR_RATIO        56.0f
#define ENCODER_PPR             13.0f    
#define ENCODER_MULTIPLIER      4.0f     
#define CONTROL_PERIOD_S        0.01f     // 控制周期(秒)  100Hz 

/* 减速箱输出轴转一圈对应的总脉冲数 */
#define PULSES_PER_SHAFT_REV    (ENCODER_PPR * ENCODER_MULTIPLIER * MOTOR_GEAR_RATIO)

/* 脉冲增量转输出轴 RPM 的转换系数: (60 / T) / PulsesPerRev */
#define PULSE_TO_RPM_COEF       (60.0f / (CONTROL_PERIOD_S * PULSES_PER_SHAFT_REV))

typedef struct {
    TIM_HandleTypeDef* htim_;
    uint32_t channel_in1_;
    uint32_t channel_in2_;
    int32_t current_speed_;
} MotorHandleType;

#ifdef __cplusplus
extern "C" {
#endif

void bspMotorInit(void);
void bspMotorSetSpeed(uint8_t motor_id, int8_t speed, uint8_t decay_mask);
void bspMotorSetOffline(uint8_t motor_id);

#ifdef __cplusplus
}
#endif
