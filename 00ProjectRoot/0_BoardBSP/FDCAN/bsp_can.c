#include "bsp_can.h"
#include <string.h>

static const uint32_t dlc_table[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

/* 可选诊断不能在失去ACK时被自动重传卡在队头。全局只跟踪一条
 * RTR，保存它实际占用的发送缓冲位，避免取消任何控制帧。 */
#define REMOTE_TX_TIMEOUT_MS 20U
static struct
{
    FDCAN_HandleTypeDef *can;
    uint32_t buffer;
    uint32_t tick;
} remote_tx;

static uint8_t RemotePending(void)
{
    return remote_tx.can != NULL && remote_tx.can->State == HAL_FDCAN_STATE_BUSY &&
           HAL_FDCAN_IsTxBufferMessagePending(remote_tx.can, remote_tx.buffer) != 0U;
}

static void CancelRemote(void)
{
    if (RemotePending())
    {
        (void)HAL_FDCAN_AbortTxRequest(remote_tx.can, remote_tx.buffer);
    }
    remote_tx.can = NULL;
}

void BSP_CAN_ServiceRemote(void)
{
    if (remote_tx.can != NULL &&
        (!RemotePending() || (uint32_t)(HAL_GetTick() - remote_tx.tick) >= REMOTE_TX_TIMEOUT_MS))
    {
        CancelRemote();
    }
}

HAL_StatusTypeDef BSP_CAN_Start(FDCAN_HandleTypeDef *can)
{
    if (can == NULL) return HAL_ERROR;
    if (remote_tx.can == can) CancelRemote();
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

static HAL_StatusTypeDef QueueFrame(FDCAN_HandleTypeDef *can, uint32_t id,
                                    const uint8_t *data, uint8_t length,
                                    uint32_t frame_type)
{
    if (can == NULL || id > 0x7FFU || length > 8U) return HAL_ERROR;

    /* 外设没启动时发送一定失败，重试也没用，必须与队列满区分开。
     * 这一条不能省：未启动时TXFQS读回0，下面的空闲数检查会误判成"队列满"。
     */
    if (can->State != HAL_FDCAN_STATE_BUSY) return HAL_ERROR;

    /* TX FIFO满时，HAL同样只返回HAL_ERROR，仅多置一个错误位，
     * 调用方无法区分"等几毫秒重发就能成功"和"真失败"。
     * 所以发送前先查空闲数：满则返回HAL_BUSY，由上层稍后重试。
     * 发送只有主循环一个来源，检查与入队之间不会被其他发送者插入。
     */
    if (HAL_FDCAN_GetTxFifoFreeLevel(can) == 0U) return HAL_BUSY;

    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t payload[8] = {0};
    /* HAL会按DLC读取暂存区。远程帧的DLC描述回包长度，线上没有数据。 */
    if (data != NULL && length != 0U) memcpy(payload, data, length);
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = frame_type;
    header.DataLength = dlc_table[length];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    /* HAL_OK只代表报文入队，不等于对方收到或执行。 */
    return HAL_FDCAN_AddMessageToTxFifoQ(can, &header, payload);
}

HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                               const uint8_t *data, uint8_t length)
{
    if (can == NULL || id > 0x7FFU || length > 8U ||
        (data == NULL && length != 0U)) return HAL_ERROR;
    /* 主循环只有一个发送入口；在复用发送槽之前清除诊断记录。
     * 因此待发RTR可以让路，已完成RTR的槽位也不会误指向新控制帧。 */
    if (remote_tx.can == can) CancelRemote();
    return QueueFrame(can, id, data, length, FDCAN_DATA_FRAME);
}

HAL_StatusTypeDef BSP_CAN_RequestRemote(FDCAN_HandleTypeDef *can,
                                       uint32_t id, uint8_t expected_length)
{
    if (can == NULL || id > 0x7FFU || expected_length > 8U) return HAL_ERROR;
    BSP_CAN_ServiceRemote();
    if (remote_tx.can != NULL) return HAL_BUSY;
    HAL_StatusTypeDef result = QueueFrame(can, id, NULL, expected_length, FDCAN_REMOTE_FRAME);
    if (result == HAL_OK)
    {
        remote_tx.can = can;
        remote_tx.buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(can);
        remote_tx.tick = HAL_GetTick();
    }
    return result;
}

uint8_t BSP_CAN_TxQueueDrained(FDCAN_HandleTypeDef *can)
{
    /* 未启动时TXFQS读回0，会被误读成"队列满"而永远等不到排空；
     * 外设没接管也没有待发帧可言，直接按"没排空"返回，让上层等它的超时。
     */
    if (can == NULL || can->State != HAL_FDCAN_STATE_BUSY) return 0U;

    return (HAL_FDCAN_GetTxFifoFreeLevel(can) ==
            can->Init.TxFifoQueueElmtsNbr) ? 1U : 0U;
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
