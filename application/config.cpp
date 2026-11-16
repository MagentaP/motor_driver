#include "config.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_flash_ex.h"
#include "gpio.h"
/*
config
[15:9]  [8:7]           [6]             [5]             [4:0]
can_id  |feedback rate  |motor 2 type   |motor 1 type   |mode
*/
extern "C" unsigned char _config_start[];   /* = 0x08007C00 */
extern "C" unsigned char _config_size[];     /* = 0x400 */
extern "C" unsigned char _config_end[];     /* = 0x08008000 */

const uint32_t CONFIG_START_ADDR = ((uint32_t)_config_start);
const uint32_t CONFIG_SIZE = ((uint32_t)_config_size);
const uint32_t TIMEOUT_MS = 3000;

// Default config: CAN_ID 0x101，FB 200 Hz, motor type both 530, INITIALIZED
static uint16_t config = 0b1111111111100000;    

enum Mode
{
    INITIALIZED         = 0b00000,
    CONFIGURING_RATE    = 0b10000,
    CONFIGURING_MOTOR2  = 0b11000,
    CONFIGURING_MOTOR1  = 0b11100,
    CONFIGURING_CAN     = 0b11110,
    UNINITIALIZED       = 0b11111,
};

enum Feedback_Rate
{
    FB_50HZ     = 0b00,
    FB_100HZ    = 0b10,
    FB_200HZ    = 0b11,
};


static uint16_t getFlash(uint32_t offset)
{
    return *(volatile uint16_t*)(CONFIG_START_ADDR + offset);
}

static uint8_t isConfigInitialized(uint16_t config)
{
    return !(config & UNINITIALIZED);
}

static void erasePage()
{
    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = CONFIG_START_ADDR;
    erase.NbPages     = 1U;
    uint32_t erase_err;
    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&erase, &erase_err);
    HAL_FLASH_Lock();
}

static void write2Bits(uint32_t &iter, uint16_t data)
{
    // If the iteration exceeds the page, a page wide erase should be execuated
    if (iter >= CONFIG_SIZE)
    {
        erasePage();
        iter = 0;
        write2Bits(iter, config);        // iter = 0
    }

    uint32_t address = iter + CONFIG_START_ADDR;
    if (address & 0b1)
    {
        address &= 0xFFFE;
    }
    HAL_FLASH_Unlock();
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, data);
    HAL_FLASH_Lock();
    iter += 2;
}

static uint8_t updateConfig(uint16_t &config_iter, uint32_t &iter)
{
    switch (config_iter & UNINITIALIZED)
    {
        case CONFIGURING_RATE:
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            for (int i = 8; i > 7; i --)
            {
                if (config_iter & (0b1 << i))
                {
                    config_iter &= ~(uint16_t)(1u << i);
                    write2Bits(iter, config_iter);
                    break;
                }
            }
            HAL_Delay(TIMEOUT_MS);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            config_iter &= 0b1111111111100000 | INITIALIZED;
            write2Bits(iter, config_iter);
            return 0;
            break;
        case CONFIGURING_MOTOR2:
            config_iter &= 0b1111111111100000 | CONFIGURING_RATE;
            write2Bits(iter, config_iter);
            for (int i = 0; i < 16; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(200);
            }
            config_iter &= 0b1111111110100000 | CONFIGURING_RATE;
            write2Bits(iter, config_iter);
            return 1;
            break;
        case CONFIGURING_MOTOR1:
            config_iter &= 0b1111111111100000 | CONFIGURING_MOTOR2;
            write2Bits(iter, config_iter);
            for (int i = 0; i < 30; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(100);
            }
            config_iter &= 0b1111111111000000 | CONFIGURING_MOTOR2;
            write2Bits(iter, config_iter);
            return 1;
            break;
        case CONFIGURING_CAN:
            for (int i = 15; i > 8; i --)
            {
                if (config_iter & (0b1 << i))
                {
                    config_iter &= ~(uint16_t)(1u << i);
                    write2Bits(iter, config_iter);
                    break;
                }
            }
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(100);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(TIMEOUT_MS);
            config_iter &= 0b1111111111100000 | CONFIGURING_MOTOR1;
            write2Bits(iter, config_iter);
            return 1;
            break;
        case UNINITIALIZED:
        case INITIALIZED:
        default:
            config_iter = 0b1111111111100000 | CONFIGURING_CAN;
            write2Bits(iter, config_iter);
            HAL_Delay(1000);
            write2Bits(iter, config);
            config_iter = config;
            return 0;
            break;
    }
}

uint16_t getConfig()
{
    uint16_t config_iter = 0xFFFF;
    uint32_t iter = 0;

    // Set config with the lastest functionable config
    // Set config_iter with the lastest config
    for (iter = 0; iter < CONFIG_SIZE; iter += 2)
    {
        uint16_t config_temp = getFlash(iter);
        if (isConfigInitialized(config_temp))
        {
            config = config_temp;
        }
        if (config_temp == 0xFFFF)
        {
            break;
        }
        config_iter = config_temp;
    }

    while(updateConfig(config_iter, iter));
    return config_iter;
}
