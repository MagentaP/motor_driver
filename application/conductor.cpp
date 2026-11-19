#include "conductor.h"
#include "led.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
/*
protocol:
transmit:
    can_id: 0x210 + id
    data:
        [0]     motor 1 angle low
        [1]     motor 1 angle high
        [2]     motor 1 velocity low
        [3]     motor 1 velocity high
        [4]     motor 2 angle low
        [5]     motor 2 angle high
        [6]     motor 2 velocity low
        [7]     motor 2 velocity high
receive:
    can_id: 0x207 + id_offset
        offset range: [0, F]
    data:
        [0]     command mask
            [7:6]       [5]             [4]             [...]   [0]     
            reserved    |motor 6 valid  |motor 5 valid  |...    |motor 1 valid
            0 - invalid, the corresponding driver won't decode the msg(also feedback won't be given if in FB_ON_MSG mode)
            1 - valid, the corresponding driver will decode the msg and give feedback on current situation if in FB_ON_MSG mode
        [1]     decay mask
            [7:6]       [5]             [4]             [...]   [0]     
            reserved    |motor 6 decay  |motor 5 decay  |...    |motor 1 decay
            0 - slow decay
            1 - fast decay
        [2]     motor 1 target duty: motor 1 target duty on can_id: 0x210 + id_offset
        [3]     motor 2 target duty: motor 2 target duty on can_id: 0x210 + id_offset
        [4]     motor 3 target duty: motor 1 target duty on can_id: 0x211 + id_offset
        [5]     motor 4 target duty: motor 2 target duty on can_id: 0x211 + id_offset
        [6]     motor 5 target duty: motor 1 target duty on can_id: 0x212 + id_offset
        [7]     motor 6 target duty: motor 2 target duty on can_id: 0x212 + id_offset
            duty type:  int8_t 
            duty range: [-100, 100]
*/

extern CAN_HandleTypeDef hcan;

Config config;
static uint8_t conflict_fading_cnt = 0;
static uint8_t motor_timeout_cnt[2] = {0};

static void checkIdConflict(uint32_t id)
{
    if (id == static_cast<uint32_t>(config.id + 0x210))
    {
        config.mode = ID_CONFLICT;
        conflict_fading_cnt = 0;
        bspMotorSetOffline(0);
        bspMotorSetOffline(1);
    }
}

static void fadeIdConflict(uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (dt < 100)
    {
        return;
    }
    last_stamp = stamp + dt - 100;

    if (config.mode == ID_CONFLICT)
    {
        if (++conflict_fading_cnt > 10)
        {
            config.mode = NORMAL;
        }
    }
}

static uint8_t decodeMsg(uint32_t id, uint8_t* data)
{
    uint8_t status = 0;
    // Check ID range
    if (id >= static_cast<uint32_t>(config.id + 0x205) && id <= static_cast<uint32_t>(config.id + 0x207))
    {
        int8_t id_offset = config.id + 0x207 - id;
    
        for (uint8_t i = 0; i < 2; i ++)
        {
            // Check if this cmd is valid
            if (data[0] & (0b1 << (id_offset * 2 + i)))
            {
                status = 1;
                motor_timeout_cnt[i] = 0;
                if (config.mode == ID_CONFLICT)
                {
                    bspMotorSetOffline(0);
                    bspMotorSetOffline(1);
                }
                else
                {
                    bspMotorSetSpeed(i, data[2 + id_offset * 2 + i], (data[1] >> (id_offset * 2 + i)) & 0b1);
                }
            }
        }
    }
    return status;
}

static void checkMotorTimeout(uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (dt < 100)
    {
        return;
    }

    for (uint8_t i = 0; i < 2; i ++)
    {
        if (motor_timeout_cnt[i] <= 5)
        {
            motor_timeout_cnt[i] ++;
        }
        else
        {
            bspMotorSetOffline(i);
        }
    }

    last_stamp = stamp + dt - 100;
}

static void sendFeedback()
{
    uint8_t data[8] = {0};

    if (!config.motor_type)
    {
        for (uint8_t i = 0; i < 2; i ++)
        {
            uint16_t angle = (uint16_t)bspGetEncoderTotalPulse(i);
            uint16_t vel   = (uint16_t)bspGetEncoderDeltaPulse(i);
    
            data[i * 4 + 0] = (uint8_t)(angle & 0xFFU);
            data[i * 4 + 1] = (uint8_t)(angle >> 8);
            data[i * 4 + 2] = (uint8_t)(vel   & 0xFFU);
            data[i * 4 + 3] = (uint8_t)(vel   >> 8);
        }
    }

    bspCanTransmit(&hcan, config.id + 0x210, data);
}

static void sendFeedback(uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (config.feedback_interval == 0 || dt < config.feedback_interval)
    {
        return;
    }

    sendFeedback();

    last_stamp = stamp + dt - config.feedback_interval;
}

static void canRxCallback(uint32_t id, uint8_t* data)
{
    checkIdConflict(id);
    if (!decodeMsg(id, data))
    {
        return;
    }
    if (config.feedback_interval == 0)
    {
        sendFeedback();
    }
}

static void updateEncoder(uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (dt < 5)
    {
        return;
    }

    bspEncoderUpdate(0);
    bspEncoderUpdate(1);

    last_stamp = stamp + dt - 5;
}

void initConductor()
{
    getConfig(&config);
    bspCanRegisterCallback(CanRxCallback(canRxCallback));
    while(bspCanInit(&hcan) != HAL_OK);
    bspMotorInit();
    bspEncoderInit();
}

void updateConductor(uint8_t stamp)
{
    updateLed(&config, stamp);
    fadeIdConflict(stamp);
    updateEncoder(stamp);
    sendFeedback(stamp);
    checkMotorTimeout(stamp);
}
