#include "config.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_flash_ex.h"
/*
config
[15:8]      [7:5]   [4:3]           [2:0]
reserved    |can_id |feedback rate  |mode
Caution: The hardware flash controller could not write any data smaller than uint16_t
*/
extern "C" unsigned char _config_start[];   /* = 0x08007C00 */
extern "C" unsigned char _config_size[];     /* = 0x400 */
extern "C" unsigned char _config_end[];     /* = 0x08008000 */

const uint32_t CONFIG_START_ADDR = ((uint32_t)_config_start);
const uint32_t CONFIG_SIZE = ((uint32_t)_config_size);
const uint32_t TIMEOUT_MS = 3000;

// Default config: CAN_ID 0x101，FB 200 Hz, USING_56_ENC
static uint16_t config = 0b1111111111111000;    

enum Mode
{
    USING_56_ENC        = 0b000,
    CONFIGURING_35_ENC  = 0b010,
    USING_35_ENC        = 0b100,
    USING_NO_ENC        = 0b110,
    CONFIGURING_MOTOR   = 0b001,
    CONFIGURING_RATE    = 0b011,
    CONFIGURING_CAN     = 0b101,
    UNINITIALIZED       = 0b111,
};

enum Feedback_Rate
{
    FB_200HZ    = 0b00,
    FB_100HZ    = 0b01,
    FB_50HZ     = 0b10,
    FB_ON_MSG   = 0b11,
};


static uint16_t getFlash(uint32_t offset)
{
    return *(volatile uint16_t*)(CONFIG_START_ADDR + offset);
}

static uint8_t isConfigInitialized(uint16_t config)
{
    switch (config & 0b111)
    {
        case USING_56_ENC:
        case USING_35_ENC:
        case USING_NO_ENC:
            return 1;
        default:
            return 0;
    }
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
        case CONFIGURING_35_ENC:
            config_iter = (config_iter & ~0b111) | USING_NO_ENC;
            write2Bits(iter, config_iter);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(TIMEOUT_MS);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            config_iter = (config_iter & ~0b111) | USING_35_ENC;
            write2Bits(iter, config_iter);
            return 0;
            break;
        case CONFIGURING_MOTOR:
            config_iter = (config_iter & ~0b111) | CONFIGURING_35_ENC;
            write2Bits(iter, config_iter);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(TIMEOUT_MS);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            config_iter = (config_iter & ~0b111) | USING_56_ENC;
            write2Bits(iter, config_iter);
            return 0;
            break;
        case CONFIGURING_RATE:
        {
            uint8_t fb_rate_iter = static_cast<uint8_t>((config_iter & 0b11000) + 0b1000);
            fb_rate_iter &= 0b11000;
            config_iter &= ~ 0b11000;
            config_iter |= fb_rate_iter;
            write2Bits(iter, config_iter);
            for (int i = 0; i < 30; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(100);
            }
            config_iter = (config_iter & ~0b111) | CONFIGURING_MOTOR;
            write2Bits(iter, config_iter);
            return 1;
            break;
        }
        case CONFIGURING_CAN:
        {
            uint8_t id_iter = static_cast<uint8_t>((config_iter & 0b11100000) + 0b100000);
            config_iter &= ~ 0b11100000;
            config_iter |= id_iter;
            write2Bits(iter, config_iter);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(100);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(TIMEOUT_MS);
            config_iter = (config_iter & ~0b111) | CONFIGURING_RATE;
            write2Bits(iter, config_iter);
            return 1;
            break;
        }
        case USING_56_ENC:
        case USING_35_ENC:
        case USING_NO_ENC:
        case UNINITIALIZED: // It's the default value of config_iter instead of the last config in flash
        default:
            config_iter = 0b1111111111111000 | CONFIGURING_CAN;
            write2Bits(iter, config_iter);
            HAL_Delay(1000);
            write2Bits(iter, config);
            config_iter = config;
            return 0;
            break;
    }
}

static void convertConfig(uint16_t config_in, Config* config_out)
{
    config_out->mode = NORMAL;
    config_out->id = ((config_in >> 5) & 0b111) + 1;
    switch ((config_in >> 3) & 0b11)
    {
        case FB_ON_MSG:
            config_out->feedback_interval = 0;
            break;
        case FB_50HZ:
            config_out->feedback_interval = 20;
            break;
        case FB_100HZ:
            config_out->feedback_interval = 10;
            break;
        case FB_200HZ:
        default:
            config_out->feedback_interval = 5;
            break;
    }
    switch (config_in & 0b111)
    {
        case USING_56_ENC:
            config_out->motor_type = 0;
            break;
        case USING_35_ENC:
            config_out->motor_type = 1;
            break;
        case USING_NO_ENC:
            config_out->motor_type = 2;
            break;
        default:
            config_out->motor_type = 0;
            break;
    }
}

static void getLatest(uint32_t& iter, uint16_t& config_iter)
{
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
}


void getConfig(Config* config_out)
{
    uint16_t config_iter = 0xFFFF;
    uint32_t iter = 0;

    // Set config with the lastest functionable config
    // Set config_iter with the lastest config
    getLatest(iter, config_iter);

    while(updateConfig(config_iter, iter));
    convertConfig(config_iter, config_out);
}
