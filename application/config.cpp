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

const uint32_t CONFIG_START_ADDR = _config_start;
const uint32_t CONFIG_SIZE = _config_size;
const uint32_t TIMEOUT_MS = 3000;

static uint16_t getFlash(uint32_t offset)
{
    return *(uint16_t*)(CONFIG_START_ADDR + offset);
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
    while(HAL_FLASH_Unlock() != HAL_OK);
    HAL_FLASHEx_Erase(&erase, nullptr);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, (uint32_t)CONFIG_START_ADDR, (uint64_t)(config << 8 | config_iter));
    while(HAL_FLASH_Lock() != HAL_OK);
}

static void write2Bits(uint32_t address, uint16_t data)
{
    address += CONFIG_START_ADDR;
    if (address & 0b1)
    {
        address &= 0xFFFE;
    }
    while(HAL_FLASH_Unlock() != HAL_OK);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, static_cast<uint64_t>(data));
    while(HAL_FLASH_Lock() != HAL_OK);
}

static uint8_t updateConfig(uint16_t latest_functionable_config, uint16_t &latest_config, int iter)
{
    switch (latest_config & UNINITIALIZED)
    {
        case INITIALIZED:
            // This case shouldn't be selected, so there's no operations
            return 0;
            break;
        case CONFIGURING_RATE:
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            for (int i = 8; i > 7; i --)
            {
                if (last_config & (0b1 << i))
                {
                    last_config &= 0xFF & 0b1 << i;
                    write2Bits(iter, last_config);
                    break;
                }
            }
            HAL_Delay(TIMEOUT_MS);
            last_config &= 0b1111111111100000 | INITIALIZED;
            write2Bits(iter, last_config);
            return 0;
            break;
        case CONFIGURING_MOTOR2:
            last_config &= 0b1111111111100000 | CONFIGURING_RATE;
            write2Bits(iter, last_config);
            for (int i = 0; i < 16; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(200);
            }
            last_config &= 0b1111111110100000 | CONFIGURING_RATE;
            write2Bits(iter, last_config);
            return 1;
            break;
        case CONFIGURING_MOTOR1:
            last_config &= 0b1111111111100000 | CONFIGURING_MOTOR2;
            write2Bits(iter, last_config);
            for (int i = 0; i < 30; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(100);
            }
            last_config &= 0b1111111111000000 | CONFIGURING_MOTOR2;
            write2Bits(iter, last_config);
            return 1;
            break;
        case CONFIGURING_CAN:
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay_(100);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            for (int i = 15; i > 8; i --)
            {
                if (last_config & (0b1 << i))
                {
                    last_config &= 0xFF & 0b1 << i;
                    write2Bits(iter, last_config);
                    break;
                }
            }
            HAL_Delay(TIMEOUT_MS);
            last_config &= 0b1111111111100000 | CONFIGURING_MOTOR1;
            write2Bits(iter, last_config);
            return 1;
            break;
        case UNINITIALIZED:
        default:
            last_config &= 0b1111111111100000 | CONFIGURING_CAN;
            write2Bits(iter, last_config);
            HAL_Delay(TIMEOUT_MS);
            write2Bits(iter, latest_functionable_config);
            config_iter = latest_functionable_config;
            return 0;
            break;
    }
}

uint16_t getConfig()
{
    uint16_t config = 0b0000000111100000;    // Default config: CAN_ID 0x101 FB 200 Hz, motor type both 530, INITIALIZED
    uint16_t config_iter = 0x00FF;
    
    // Set config with the lastest functionable config
    // Set config_iter with the lastest config
    int iter = 0;
    for (iter = 0; iter < CONFIG_SIZE; iter += 2)
    {
        config_iter = getFlash(iter);
        if (isConfigInitialized(config_iter))
        {
            config = config_iter;
        }
        else
        {
            break;
        }
    }

    // If the iteration pointed at the last Bit of the page, a page wide erase should be execuated
    if (iter >= CONFIG_SIZE - 2)
    {
        erasePage();
        write2Bits(0, config);        // iter = 0
        write2Bits(2, config_iter);   // iter = 2
        iter = 2;
    }

    while(updateConfig(config, config_iter, iter));
    return config_iter;
}
