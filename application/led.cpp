#include "led.h"
#include "stm32f1xx_hal.h"

static void updateNormal(Config* config)
{
    static int8_t id_double = config->id * 2;
    id_double --;
    if (id_double >= 0)
    {
        HAL_GPIO_WritePin(
            GPIOB, 
            GPIO_PIN_9, 
            id_double % 2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    else if (id_double < -10)
    {
        id_double = config->id * 2;
    }
}

static void updateConflict(Config* config)
{
    static uint8_t iter = 0;
    iter ++;
    if (iter >= 3)
    {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
        iter = 0;
    }
}

void updateLed(Config* config, uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (dt < 150)
    {
        return;
    }
    last_stamp = stamp + dt - 150;

    switch (config->mode)
    {
        case NORMAL:
        case TIMEOUT:
            updateNormal(config);
            break;
        case ID_CONFLICT:
            updateConflict(config);
            break;
        default:
            break;
    }
}