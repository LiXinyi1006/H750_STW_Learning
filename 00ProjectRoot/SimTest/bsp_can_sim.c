#include "bsp_can_sim.h"
#include <math.h>
#include <string.h>

/* STW协议的命令字就在CAN ID低5位，模拟层只按位取，不依赖设备层头文件。
 * 这里重新写一遍常量是刻意的：模拟层如果include设备层头文件，
 * 就可能被设备层误当成"依赖方向反了"的先例。
 */
#define SIM_CMD_SET_AXIS_STATE  0x07U
#define SIM_CMD_SET_VELOCITY    0x0DU
#define SIM_CMD_SET_POSITION    0x0CU
#define SIM_CMD_SET_INPUT_TORQUE 0x0EU
#define SIM_CMD_SET_LIMITS      0x0FU

/* 0x0C后4字节里力矩前馈的编码：int16、单位0.001N·m。
 * 这里按协议解一遍，而不是直接读设备层的宏——模拟层要能独立地
 * 判断"发出去的字节对不对"，读被测代码的宏就成了自己证明自己。
 */
#define SIM_TORQUE_FF_SCALE     0.001f

/* 浮点比较容差：用例给的目标值经过减速比和方向换算，
 * 不能用==比较。
 */
#define SIM_VALUE_EPSILON       1e-4f

#define SIM_CAN_BUS_COUNT       2U
#define SIM_CAN_RX_QUEUE_SIZE   32U

typedef struct
{
    BSP_CAN_Frame frames[SIM_CAN_RX_QUEUE_SIZE];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
} SimCan_RxQueue;

/* 每条总线一份模拟状态。两件容易混起来的事在这里是分开的两个字段：
 *
 *   send_result  下一次BSP_CAN_Send返回什么。HAL_OK只代表"报文进了队列"，
 *                对接真实bsp_can.c的契约，不代表对方收到、更不代表发完了。
 *   drained      队列当前是否为空。报文刚入队时队列里恰恰是有东西的，
 *                所以"发成功了"不但推不出"排空了"，方向还是相反的。
 *
 * 绑成一个字段就没法验证"停止命令已入队、但还没发完"这段等待——
 * 而那正是停止流程里唯一需要等待的部分。
 *
 * drained默认1（空队列）：模拟层没有时间轴，默认认为帧发出去就离开了队列。
 * 要构造"一直发不完"，用SimCan_SetTxQueueDrained显式压住。
 */
typedef struct
{
    FDCAN_HandleTypeDef *handle;  /* 登记的总线句柄，NULL表示这条总线没登记 */
    uint8_t started;              /* BSP_CAN_Start调用过 */
    uint8_t drained;              /* 发送队列是否为空 */
    HAL_StatusTypeDef send_result;
} SimCan_BusState;

static SimCan_RxQueue rx_queues[SIM_CAN_BUS_COUNT];
static SimCan_BusState bus_state[SIM_CAN_BUS_COUNT];

static SimCan_TxRecord tx_log[SIM_CAN_LOG_CAPACITY];
static uint32_t log_count;
static uint32_t log_overflow;

void SimCan_Reset(void)
{
    memset(rx_queues, 0, sizeof(rx_queues));
    memset(bus_state, 0, sizeof(bus_state));
    memset(tx_log, 0, sizeof(tx_log));

    /* 句柄和started保持为0，等SimCan_RegisterBus和BSP_CAN_Start来填 */
    for (uint8_t i = 0U; i < SIM_CAN_BUS_COUNT; i++)
    {
        bus_state[i].drained = 1U;
        bus_state[i].send_result = HAL_OK;
    }

    log_count = 0U;
    log_overflow = 0U;
}

void SimCan_RegisterBus(FDCAN_HandleTypeDef *can, uint8_t bus_index)
{
    if (can == NULL || bus_index >= SIM_CAN_BUS_COUNT) return;

    bus_state[bus_index].handle = can;
    bus_state[bus_index].started = 0U;
}

void SimCan_SetSendResult(uint8_t bus_index, HAL_StatusTypeDef result)
{
    if (bus_index >= SIM_CAN_BUS_COUNT) return;
    bus_state[bus_index].send_result = result;
}

void SimCan_SetTxQueueDrained(uint8_t bus_index, uint8_t drained)
{
    if (bus_index >= SIM_CAN_BUS_COUNT) return;
    bus_state[bus_index].drained = (drained != 0U) ? 1U : 0U;
}

/* 句柄 -> 总线下标。认不出来的句柄一律当成"没有这条总线"，
 * 不猜、不默认成第0条：猜错会让用例在错误的总线上验证成功。
 */
static uint8_t BusOf(FDCAN_HandleTypeDef *can)
{
    if (can == NULL) return SIM_CAN_BUS_COUNT;

    for (uint8_t i = 0U; i < SIM_CAN_BUS_COUNT; i++)
    {
        if (bus_state[i].handle == can) return i;
    }
    return SIM_CAN_BUS_COUNT;
}

uint8_t SimCan_PushRx(uint8_t bus_index, uint32_t id,
                      const uint8_t *data, uint8_t length)
{
    if (bus_index >= SIM_CAN_BUS_COUNT || length > 8U) return 0U;
    if (data == NULL && length != 0U) return 0U;

    SimCan_RxQueue *queue = &rx_queues[bus_index];

    if (queue->count >= SIM_CAN_RX_QUEUE_SIZE) return 0U;

    BSP_CAN_Frame *frame = &queue->frames[queue->tail];
    frame->id = id;
    frame->length = length;

    if (length != 0U) memcpy(frame->data, data, length);

    queue->tail = (uint8_t)((queue->tail + 1U) % SIM_CAN_RX_QUEUE_SIZE);
    queue->count++;
    return 1U;
}

void SimCan_ClearRx(void)
{
    /* 头和尾一起归零即可，count=0时两个下标指向哪都一样 */
    memset(rx_queues, 0, sizeof(rx_queues));
}

uint32_t SimCan_TxAcceptedCount(void)
{
    return log_count;
}

const SimCan_TxRecord *SimCan_TxAccepted(uint32_t index)
{
    if (index >= log_count) return NULL;
    return &tx_log[index];
}

void SimCan_ClearLog(void)
{
    log_count = 0U;
    log_overflow = 0U;
}

uint32_t SimCan_LogOverflow(void)
{
    return log_overflow;
}

uint8_t SimCan_SentCommand(uint8_t cmd)
{
    for (uint32_t i = 0U; i < log_count; i++)
    {
        if (tx_log[i].cmd == cmd) return 1U;
    }
    return 0U;
}

uint8_t SimCan_SentValue(uint8_t cmd, uint8_t node_id, float value)
{
    for (uint32_t i = 0U; i < log_count; i++)
    {
        if (tx_log[i].cmd != cmd) continue;
        if (tx_log[i].node_id != node_id) continue;
        if (fabsf(tx_log[i].value - value) <= SIM_VALUE_EPSILON) return 1U;
    }
    return 0U;
}

uint8_t SimCan_SentValue2(uint8_t cmd, uint8_t node_id, float value2)
{
    for (uint32_t i = 0U; i < log_count; i++)
    {
        if (tx_log[i].cmd != cmd) continue;
        if (tx_log[i].node_id != node_id) continue;
        if (fabsf(tx_log[i].value2 - value2) <= SIM_VALUE_EPSILON) return 1U;
    }
    return 0U;
}

uint8_t SimCan_SentPositionWithTorqueFF(uint8_t node_id, float position_rev,
                                        float torque_nm)
{
    for (uint32_t i = 0U; i < log_count; i++)
    {
        if (tx_log[i].cmd != SIM_CMD_SET_POSITION) continue;
        if (tx_log[i].node_id != node_id) continue;
        if (fabsf(tx_log[i].value - position_rev) > SIM_VALUE_EPSILON) continue;
        if (fabsf(tx_log[i].value2 - torque_nm) <= SIM_VALUE_EPSILON) return 1U;
    }
    return 0U;
}

uint8_t SimCan_LastValue(uint8_t cmd, uint8_t node_id, float *out)
{
    if (out == NULL) return 0U;
    *out = NAN;

    for (uint32_t i = log_count; i > 0U; i--)
    {
        if (tx_log[i - 1U].cmd != cmd) continue;
        if (tx_log[i - 1U].node_id != node_id) continue;

        *out = tx_log[i - 1U].value;
        return 1U;
    }
    return 0U;
}

uint8_t SimCan_SentAxisState(uint8_t node_id, uint8_t axis_state)
{
    for (uint32_t i = 0U; i < log_count; i++)
    {
        if (tx_log[i].cmd != SIM_CMD_SET_AXIS_STATE) continue;
        if (tx_log[i].node_id != node_id) continue;
        if (fabsf(tx_log[i].value - (float)axis_state) <= SIM_VALUE_EPSILON)
        {
            return 1U;
        }
    }
    return 0U;
}

/* ------------------------------------------------------------------
 * 下面是BSP_CAN的三个接口：签名与真实bsp_can.c完全一致，
 * 链接时二选一，被测代码分不出区别。
 * ------------------------------------------------------------------ */

HAL_StatusTypeDef BSP_CAN_Start(FDCAN_HandleTypeDef *can)
{
    /* 不碰任何寄存器，只把这条总线标记成已启动：模拟层要模拟的是
     * "总线可用"这个前提。真实FDCAN外设在本构建里从未被HAL_FDCAN_Start
     * 启动过，所以就算上面的记录逻辑出了问题，也不会有帧真的上总线。
     *
     * 没登记过的句柄不给启动成功：否则用例忘了RegisterBus时，
     * 后面的发送会"成功"，而真实版本对未知外设一定返回HAL_ERROR。
     */
    uint8_t bus = BusOf(can);
    if (bus >= SIM_CAN_BUS_COUNT) return HAL_ERROR;

    bus_state[bus].started = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                               const uint8_t *data, uint8_t length)
{
    if (id > 0x7FFU || length > 8U) return HAL_ERROR;
    if (data == NULL && length != 0U) return HAL_ERROR;

    /* 未登记或未启动：与真实版本一致返回HAL_ERROR（那边是State不是BUSY）。
     * 这种状态下重发不会成功，必须和"HAL_BUSY稍后重发"分开。
     */
    uint8_t bus = BusOf(can);
    if (bus >= SIM_CAN_BUS_COUNT || bus_state[bus].started == 0U)
    {
        return HAL_ERROR;
    }

    /* 按真实bsp_can的契约：返回HAL_BUSY那一帧没有发出去。
     * 所以只有HAL_OK才写进accepted日志——把BUSY的帧也记进去，
     * "超过速度上限时未下发速度帧"这类用例就会被测成假通过。
     */
    if (bus_state[bus].send_result != HAL_OK)
    {
        return bus_state[bus].send_result;
    }

    if (log_count < SIM_CAN_LOG_CAPACITY)
    {
        SimCan_TxRecord *record = &tx_log[log_count++];

        record->cmd = (uint8_t)(id & 0x1FU);
        record->node_id = (uint8_t)(id >> 5U);
        record->bus_index = bus;
        record->remote_length = 0U;
        record->value = 0.0f;
        record->value2 = 0.0f;

        /* 带float负载的命令把负载也记下来，用来比对换算结果 */
        if (record->cmd == SIM_CMD_SET_VELOCITY && length >= 8U)
        {
            memcpy(&record->value, data, sizeof(float));
            /* 0x0D的后4字节是float32、单位N·m，和0x0C的int16不是一回事 */
            memcpy(&record->value2, data + 4, sizeof(float));
        }
        else if (record->cmd == SIM_CMD_SET_POSITION && length >= 8U)
        {
            memcpy(&record->value, data, sizeof(float));

            /* 后4字节是两个int16，力矩前馈在后面那一个 */
            int16_t milli = 0;
            memcpy(&milli, data + 6, sizeof(milli));
            record->value2 = (float)milli * SIM_TORQUE_FF_SCALE;
        }
        else if (record->cmd == SIM_CMD_SET_INPUT_TORQUE && length >= 4U)
        {
            memcpy(&record->value, data, sizeof(float));
        }
        else if (record->cmd == SIM_CMD_SET_LIMITS && length >= 8U)
        {
            memcpy(&record->value, data, sizeof(float));
            memcpy(&record->value2, data + 4, sizeof(float));
        }
        else if (record->cmd == SIM_CMD_SET_AXIS_STATE && length >= 1U)
        {
            /* 轴状态是单字节，不是float；用value承载以便统一比较 */
            record->value = (float)data[0];
        }
    }
    else
    {
        log_overflow++;
    }

    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_RequestRemote(FDCAN_HandleTypeDef *can,
                                       uint32_t id, uint8_t expected_length)
{
    if (expected_length > 8U) return HAL_ERROR;
    const uint32_t before = log_count;
    const HAL_StatusTypeDef result = BSP_CAN_Send(can, id, NULL, 0U);
    if (log_count > before) tx_log[before].remote_length = expected_length;
    return result;
}

void BSP_CAN_ServiceRemote(void)
{
    /* 模拟层不模拟重传，按已有发送结果直接记录入队。 */
}

uint8_t BSP_CAN_TxQueueDrained(FDCAN_HandleTypeDef *can)
{
    /* 不查真实寄存器：真实FDCAN外设在本构建里从未启动过，读回来的
     * 空闲数只会反映硬件状态，模拟的停止流程就还是不确定的。
     *
     * 未登记或未启动一律返回0（未排空），与真实bsp_can.c一致：
     * 那边句柄为NULL或State不是BUSY时也返回0，让上层走自己的超时，
     * 而不是把"读不到状态"当成"已经排空"。
     */
    uint8_t bus = BusOf(can);
    if (bus >= SIM_CAN_BUS_COUNT || bus_state[bus].started == 0U) return 0U;

    return bus_state[bus].drained;
}

HAL_StatusTypeDef BSP_CAN_Receive(FDCAN_HandleTypeDef *can,
                                  BSP_CAN_Frame *frame)
{
    if (frame == NULL) return HAL_ERROR;

    uint8_t bus = BusOf(can);
    if (bus >= SIM_CAN_BUS_COUNT) return HAL_BUSY;

    SimCan_RxQueue *queue = &rx_queues[bus];
    if (queue->count == 0U) return HAL_BUSY;

    *frame = queue->frames[queue->head];
    queue->head = (uint8_t)((queue->head + 1U) % SIM_CAN_RX_QUEUE_SIZE);
    queue->count--;
    return HAL_OK;
}
