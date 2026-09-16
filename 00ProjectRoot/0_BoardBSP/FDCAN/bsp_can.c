#include "bsp_can.h"
#include <string.h>

static const uint32_t dlc_table[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

HAL_StatusTypeDef BSP_CAN_Start(FDCAN_HandleTypeDef *can)
{
    if (can == NULL) return HAL_ERROR;
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    /* 掩码为0：接收所有标准ID，具体节点由设备层判断。 */
    if (HAL_FDCAN_ConfigFilter(can, &filter) != HAL_OK) return HAL_ERROR;
    if (HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE)
        != HAL_OK) return HAL_ERROR;
    return HAL_FDCAN_Start(can);
}

HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                              const uint8_t *data, uint8_t length)
{
    if (can == NULL || id > 0x7FFU || length > 8U ||
        (data == NULL && length != 0U)) return HAL_ERROR;
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t payload[8] = {0};
    if (length != 0U) memcpy(payload, data, length);
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc_table[length];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    /* HAL_OK只代表报文入队，不等于对方收到或执行。 */
    return HAL_FDCAN_AddMessageToTxFifoQ(can, &header, payload);
}

HAL_StatusTypeDef BSP_CAN_Receive(FDCAN_HandleTypeDef *can, BSP_CAN_Frame *frame)
{
    if (can == NULL || frame == NULL) return HAL_ERROR;
    if (HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0) == 0U) return HAL_BUSY;
    FDCAN_RxHeaderTypeDef header = {0};
    /* HAL先复制数据再返回帧头，使用64字节暂存，避免异常FD帧写越界。 */
    uint8_t payload[64] = {0};
    HAL_StatusTypeDef status = HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0,
                                                    &header, payload);
    if (status != HAL_OK) return status;
    if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN) return HAL_ERROR;
    for (uint8_t n = 0U; n <= 8U; ++n)
    {
        if (header.DataLength == dlc_table[n])
        {
            frame->id = header.Identifier;
            frame->length = n;
            memset(frame->data, 0, sizeof(frame->data));
            memcpy(frame->data, payload, n);
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}
