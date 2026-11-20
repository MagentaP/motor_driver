#include "bsp_motor.h"

#define MAX_DUTY_VALUE 100  /* TIM ARR  */

static MotorHandleType motor_list[] = {
    [0] = {.htim_ = &htim2, .channel_in1_ = TIM_CHANNEL_1, .channel_in2_ = TIM_CHANNEL_2, .current_speed_ = 0},
    [1] = {.htim_ = &htim2, .channel_in1_ = TIM_CHANNEL_3, .channel_in2_ = TIM_CHANNEL_4, .current_speed_ = 0}};

/**
 * @brief 初始化电机相关定时器通道
 */
void bspMotorInit()
{
    HAL_TIM_PWM_Start(motor_list[0].htim_, motor_list[0].channel_in1_);
    HAL_TIM_PWM_Start(motor_list[0].htim_, motor_list[0].channel_in2_);
    HAL_TIM_PWM_Start(motor_list[1].htim_, motor_list[1].channel_in1_);
    HAL_TIM_PWM_Start(motor_list[1].htim_, motor_list[1].channel_in2_);

    bspMotorSetSpeed(0, 0, 1, 1);
    bspMotorSetSpeed(1, 0, 1, 1);
}

/**
 * @brief 设置电机速度与方向
 * @param motor_id 电机编号
 * @param speed 控制量范围 [-MAX_DUTY_VALUE, MAX_DUTY_VALUE]
 */
void bspMotorSetSpeed(uint8_t motor_id, int8_t speed, uint8_t decay_mask, uint8_t motor_type)
{
    uint32_t duty_cycle = 0;
    MotorHandleType *motor = &motor_list[motor_id];

    if (speed > MAX_DUTY_VALUE)
    {
        speed = MAX_DUTY_VALUE;
    }
    else if (speed < -MAX_DUTY_VALUE)
    {
        speed = -MAX_DUTY_VALUE;
    }

    if (decay_mask > 1)
    {
        decay_mask = 1;
    }

    speed *= -1;
    if (motor_type != 2)    // with ENC
    {
        if (speed > 0)
        {
            duty_cycle = MAX_DUTY_VALUE * decay_mask + (1 - decay_mask) * (uint32_t)speed;
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, duty_cycle);
            duty_cycle = MAX_DUTY_VALUE * decay_mask - decay_mask * (uint32_t)speed;
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, duty_cycle);
        }
        else if (speed < 0)
        {
            duty_cycle = MAX_DUTY_VALUE * decay_mask - decay_mask * (uint32_t)(-speed);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, duty_cycle);
            duty_cycle = MAX_DUTY_VALUE * decay_mask + (1 - decay_mask) * (uint32_t)(-speed);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, duty_cycle);
        }
        else
        {
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, MAX_DUTY_VALUE * decay_mask);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, MAX_DUTY_VALUE * decay_mask);
        }
    }
    else    // Without ENC
    {
        if (speed > 0)
        {
            duty_cycle = 100 - (uint32_t)speed;
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, duty_cycle);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, 0);
        }
        else if (speed < 0)
        {
            duty_cycle = 100 - (uint32_t)(-speed);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, duty_cycle);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, 100);
        }
        else
        {
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in1_, 100);
            __HAL_TIM_SET_COMPARE(motor->htim_, motor->channel_in2_, 100);
        }
    }
}

void bspMotorSetOffline(uint8_t motor_id, uint8_t motor_type)
{
    bspMotorSetSpeed(motor_id, 0, 1, motor_type);
}
