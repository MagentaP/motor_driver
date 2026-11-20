#include "bsp_encoder.h"

static EncoderInstance encoder_instances[ENCODER_NUM];
static int8_t direction[ENCODER_NUM] = {1, 1};

void bspSetEncoderDirection(uint8_t dir)
{
    for (uint8_t i = 0; i < 2; i ++)
    {
        if (dir & (0b1 << i))
        {
            direction[i] = -1;
        }
    }
}

void bspEncoderInit(void)
{
    encoder_instances[0].htim_ = &htim1;
    encoder_instances[0].delta_pulse_ = 0;
    encoder_instances[0].total_pulse_ = 0;
    encoder_instances[0].last_cnt_ = 0;
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);

    encoder_instances[1].htim_ = &htim3;
    encoder_instances[1].delta_pulse_ = 0;
    encoder_instances[1].total_pulse_ = 0;
    encoder_instances[1].last_cnt_ = 0;
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
}

void bspEncoderUpdate(uint8_t motor_id)
{
    if (motor_id >= ENCODER_NUM)
    {
        return;
    }

    EncoderInstance *enc = &encoder_instances[motor_id];

    uint16_t current_cnt = __HAL_TIM_GET_COUNTER(enc->htim_);

    enc->delta_pulse_ = (int16_t)((current_cnt - enc->last_cnt_) * direction[motor_id]);
    enc->total_pulse_ += enc->delta_pulse_;
    enc->last_cnt_ = current_cnt;
}

int16_t bspGetEncoderDeltaPulse(uint8_t motor_id)
{
    if (motor_id >= ENCODER_NUM)
        return 0;
    return encoder_instances[motor_id].delta_pulse_;
}

int32_t bspGetEncoderTotalPulse(uint8_t motor_id)
{
    if (motor_id >= ENCODER_NUM)
        return 0;
    return encoder_instances[motor_id].total_pulse_;
}
