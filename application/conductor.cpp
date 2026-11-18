#include "conductor.h"
#include "led.h"

extern CAN_HandleTypeDef hcan;

Config config;
static uint8_t conflict_fading_cnt = 0;
static void checkIdConflict(uint32_t id, uint8_t* data)
{
    if (id == static_cast<uint32_t>(config.id + 0x100))
    {
        config.mode = ID_CONFLICT;
        conflict_fading_cnt = 0;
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

static void decodeMsg(uint32_t id, uint8_t* data)
{

}

static void sendFeedback()
{
    uint8_t data[8] = {0};
    bspCanTransmit(&hcan, config.id + 0x100, data);
}

static void sendFeedback(uint8_t stamp)
{
    static uint8_t last_stamp = stamp;
    static uint8_t dt = 0;
    dt = stamp - last_stamp;
    if (dt < config.feedback_interval)
    {
        return;
    }
    last_stamp = stamp + dt - config.feedback_interval;
    sendFeedback();
}

static void canRxCallback(uint32_t id, uint8_t* data)
{
    checkIdConflict(id, data);
    decodeMsg(id, data);
    if (config.feedback_interval == 0)
    {
        sendFeedback();
    }
}

void initConductor()
{
    getConfig(&config);
    bspCanRegisterCallback(CanRxCallback(canRxCallback));
    while(bspCanInit(&hcan) != HAL_OK);
}

void updateConductor(uint8_t stamp)
{
    updateLed(&config, stamp);
    fadeIdConflict(stamp);
    sendFeedback(stamp);
}

