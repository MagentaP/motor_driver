// bsp_can.c
#include "bsp_can.h"

static CanRxCallback g_rx_callback = NULL;

void bspCanRegisterCallback(CanRxCallback callback)
{
    g_rx_callback = callback;
}

#define BSP_CAN_FILTER_BANK  0U
#define BSP_CAN_ID_BASE      0x200U
#define BSP_CAN_ID_MASK      0x7E0U

HAL_StatusTypeDef bspCanInit(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) 
    {
        return HAL_ERROR;
    }

    CAN_FilterTypeDef f = {0};
    f.FilterBank           = BSP_CAN_FILTER_BANK;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = (BSP_CAN_ID_BASE << 5);
    f.FilterIdLow          = 0x0000U;
    f.FilterMaskIdHigh     = (BSP_CAN_ID_MASK << 5);
    f.FilterMaskIdLow      = 0x0006U;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;

    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) 
    {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}
void bspCanTransmit(CAN_HandleTypeDef *hcan, uint32_t id, uint8_t *data)
{
    CAN_TxHeaderTypeDef tx_header;
    tx_header.StdId = id & 0x7FFU;
    tx_header.ExtId = 0x00U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;
    uint32_t tx_mailbox;
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
        HAL_CAN_AbortTxRequest(hcan,
            CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        
        static uint32_t last_stamp = 0;
        uint32_t now_stamp = HAL_GetTick();
        if (now_stamp - last_stamp > 1000)
        {
            HAL_CAN_Stop(hcan);
            HAL_CAN_Start(hcan); 
            last_stamp = now_stamp;
        }
    }
    HAL_CAN_AddTxMessage(hcan, &tx_header, data, &tx_mailbox);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
    {
        if (g_rx_callback != NULL)
        {
            g_rx_callback(rx_header.StdId, rx_data);
        }
    }
}
