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
extern "C" unsigned char _config_size[];     /* = 0x08008000 */
extern "C" unsigned char _config_end[];     /* = 0x08008000 */
// #define CONFIG_PAGE_ADDR  ((uint32_t)_config_start)

uint8_t hal_status = 0;
uint32_t err;   /* 0x01=PROG, 0x02=WRP, 0x04=OPTV */
uint32_t sr;              /* bit0=BSY bit2=PGERR bit4=WRPRTERR bit5=EOP */
uint32_t check_address;
uint32_t erase_err;
uint16_t last_cfg;
int temp;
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

// const uint32_t CONFIG_START_ADDR = ((uint32_t)_config_start);
// const uint32_t CONFIG_SIZE = ((uint32_t)_config_size);
const uint32_t CONFIG_START_ADDR = 0x08007C00;
const uint32_t CONFIG_SIZE = 1024;
const uint32_t TIMEOUT_MS = 3000;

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
    if (HAL_FLASH_Unlock() != HAL_OK) hal_status |= 1;
    if (HAL_FLASHEx_Erase(&erase, &erase_err) != HAL_OK) hal_status |= 2;
    if (HAL_FLASH_Lock() != HAL_OK) hal_status |= 8;
}

static void write2Bits(uint32_t &iter, uint16_t data)
{
    uint32_t address = iter + CONFIG_START_ADDR;
    if (address & 0b1)
    {
        address &= 0xFFFE;
    }
    // uint16_t old = *(volatile uint16_t*)(iter);
    // check_iter = iter;
    // if (data == old) return;
    // if (data & ~old) { hal_status |= 0x20; return; } 
    if (HAL_FLASH_Unlock() != HAL_OK) hal_status |= 1;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, data) != HAL_OK) hal_status |= 4;
    // err = HAL_FLASH_GetError();   /* 0x01=PROG, 0x02=WRP, 0x04=OPTV */
    // sr  = FLASH->SR;              /* bit0=BSY bit2=PGERR bit4=WRPRTERR bit5=EOP */
    if (HAL_FLASH_Lock() != HAL_OK) hal_status |= 8;
    iter += 2;
}

static uint8_t updateConfig(uint16_t latest_functionable_config, uint16_t &latest_config, uint32_t &iter)
{
    last_cfg = latest_config;
    temp = latest_config & UNINITIALIZED;
    switch (temp)
    {
        // case INITIALIZED:
            // This case shouldn't be selected, so there's no operations
            // return 0;
            // break;
        case CONFIGURING_RATE:
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            for (int i = 8; i > 7; i --)
            {
                if (latest_config & (0b1 << i))
                {
                    latest_config &= ~(uint16_t)(1u << i);
                    write2Bits(iter, latest_config);
                    break;
                }
            }
            HAL_Delay(TIMEOUT_MS);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            latest_config &= 0b1111111111100000 | INITIALIZED;
            write2Bits(iter, latest_config);
            return 0;
            break;
        case CONFIGURING_MOTOR2:
            latest_config &= 0b1111111111100000 | CONFIGURING_RATE;
            write2Bits(iter, latest_config);
            for (int i = 0; i < 16; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(200);
            }
            latest_config &= 0b1111111110100000 | CONFIGURING_RATE;
            write2Bits(iter, latest_config);
            return 1;
            break;
        case CONFIGURING_MOTOR1:
            latest_config &= 0b1111111111100000 | CONFIGURING_MOTOR2;
            write2Bits(iter, latest_config);
            for (int i = 0; i < 30; i++)
            {
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
                HAL_Delay(100);
            }
            latest_config &= 0b1111111111000000 | CONFIGURING_MOTOR2;
            write2Bits(iter, latest_config);
            return 1;
            break;
        case CONFIGURING_CAN:
            for (int i = 15; i > 8; i --)
            {
                if (latest_config & (0b1 << i))
                {
                    latest_config &= ~(uint16_t)(1u << i);
                    write2Bits(iter, latest_config);
                    break;
                }
            }
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(100);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);
            HAL_Delay(TIMEOUT_MS);
            latest_config &= 0b1111111111100000 | CONFIGURING_MOTOR1;
            write2Bits(iter, latest_config);
            return 1;
            break;
        case UNINITIALIZED:
        case INITIALIZED:
        // default:
            latest_config = 0b1111111111100000 | CONFIGURING_CAN;
            write2Bits(iter, latest_config);
            HAL_Delay(1000);
            // erasePage();
            write2Bits(iter, latest_functionable_config);
            latest_config = latest_functionable_config;
            return 0;
            break;
        default:
            hal_status |= 0x10;
            return 0;
            break;
    }
}

uint16_t getConfig()
{
    // erasePage();

    uint16_t config = 0b1111111111100000;    // Default config: CAN_ID 0x101 FB 200 Hz, motor type both 530, INITIALIZED
    uint16_t config_iter = 0xFFFF;
    uint32_t iter = 0;
    // write2Bits(iter, 0x1234);
    // write2Bits(iter, 0x5678);
    // config_iter = getFlash(0);
    // config_iter = getFlash(1);
    // config_iter = getFlash(2);
    // config_iter = getFlash(3);
    
    // Set config with the lastest functionable config
    // Set config_iter with the lastest config
    for (iter = 0; iter < CONFIG_SIZE; iter += 2)
    {
        int16_t config_temp = getFlash(iter);
        if (isConfigInitialized(config_temp))
        {
            config = config_temp;
        }
        if (getFlash(iter) == 0xFFFF)
        {
            break;
        }
        // if (getFlash(iter) & 0x1F != 0x00)
        // {
            config_iter = config_temp;
        // }
    }

    // If the iteration pointed at the last Bit of the page, a page wide erase should be execuated
    if (iter >= CONFIG_SIZE - 2)
    {
        erasePage();
        iter = 0;
        write2Bits(iter, config);        // iter = 0
        write2Bits(iter, config_iter);   // iter = 2
    }

    while(updateConfig(config, config_iter, iter));
    return config_iter;
}
