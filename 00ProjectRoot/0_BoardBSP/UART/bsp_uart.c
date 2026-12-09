#include "bsp_uart.h"
#if !defined(MOTOR_MANAGER_SELFTEST) && !defined(MOTOR_MANAGER_SIMTEST)
#include "force6d.h"
#include "ring_force.h"
#endif

#include <stdio.h>

/* 必须是2的幂：下标用掩码回绕，不在中断里做除法取模。
 * 环形缓冲固定空出一格用于区分"满"和"空"，实际可存RX_BUFFER_SIZE-1字节。
 */
#define RX_BUFFER_SIZE 1024U
#define RX_BUFFER_MASK (RX_BUFFER_SIZE - 1U)

/* 中断接收使用的串口句柄，回调里靠它区分是不是本模块的串口 */
static UART_HandleTypeDef *rx_uart;

/* 中断每次只收1字节，HAL收满后进入HAL_UART_RxCpltCallback */
static uint8_t rx_it_byte;

/* 环形缓冲：中断只改rx_head，主循环只改rx_tail，
 * 16位下标在Cortex-M上单次读写是原子的，所以这里不需要关中断保护。
 */
static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

/* 溢出用递增计数而不是标志位：中断只加，主循环只读。
 * 标志位需要在主循环里"读一下再清零"，那是读-改-写，
 * 中断若正好插在两步之间，刚产生的那次溢出会被一起清掉，
 * 主循环从此不知道丢过字节——正是这个机制要防的情况。
 */
static volatile uint32_t rx_overflow_count;
static uint32_t rx_overflow_seen;

/* ===== 发送 =====
 * 与接收同构：主循环只改tx_head，中断只改tx_tail，16位下标单次读写是原子的，
 * 搬数据本身不需要关中断；需要互斥的只有"确认没人正在发并占住它"这个交接点。
 *
 * 数据必须留在本缓冲里直到HAL报告这一段发完：HAL_UART_Transmit_IT只拿到指针
 * 就返回，如果指向调用方的局部数组，等它真正发送时那块内存早就被复用了。
 */
#define TX_BUFFER_SIZE 1024U
#define TX_BUFFER_MASK (TX_BUFFER_SIZE - 1U)

/* 中断发送使用的串口句柄，回调里靠它区分是不是本模块的串口 */
static UART_HandleTypeDef *tx_uart;

static volatile uint8_t tx_buffer[TX_BUFFER_SIZE];
static volatile uint16_t tx_head;          /* 主循环写：下一条消息的写入位置 */
static volatile uint16_t tx_tail;          /* 中断写：正在发送的这一段起点 */
static volatile uint16_t tx_inflight_end;  /* 本段终点，中断据此才知道空间何时释放 */
static volatile uint8_t tx_busy;

/* 丢弃按"一次调用"计数，只在主循环一侧读写 */
static uint32_t tx_drop_count;
static uint32_t tx_drop_reported;

HAL_StatusTypeDef BSP_UART_Start(UART_HandleTypeDef *uart)
{
    if (uart == NULL) return HAL_ERROR;

    rx_uart = uart;
    tx_uart = uart;
    rx_head = 0U;
    rx_tail = 0U;
    rx_overflow_count = 0U;
    rx_overflow_seen = 0U;
    tx_head = 0U;
    tx_tail = 0U;
    tx_inflight_end = 0U;
    tx_busy = 0U;
    tx_drop_count = 0U;
    tx_drop_reported = 0U;

    /* 调用之后收到的字节全部由中断搬进缓冲区，主循环不再直接读串口。
     * 如果这里失败，串口不会再有数据，必须让调用方知道。
     */
    HAL_StatusTypeDef status = HAL_UART_Receive_IT(uart, &rx_it_byte, 1U);
    if (status != HAL_OK)
    {
        rx_uart = NULL;
        tx_uart = NULL;
    }
    return status;
}

uint8_t BSP_UART_Read(uint8_t *byte)
{
    if (byte == NULL || rx_head == rx_tail) return 0U;

    *byte = rx_buffer[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) & RX_BUFFER_MASK);
    return 1U;
}

/* 计数只增不减，"上次看到的值"记在主循环这一侧，两边各自只碰一个变量，
 * 因此不需要关中断，也不会丢掉任何一次溢出事件。
 */
uint8_t BSP_UART_TakeOverflow(void)
{
    uint32_t count = rx_overflow_count;

    if (count == rx_overflow_seen) return 0U;

    rx_overflow_seen = count;
    return 1U;
}

/* 只写rx_tail，不碰rx_head，所以仍然不需要关中断：
 * 最坏情况是与中断抢一个刚到达的字节，或留一个、或少读一个，
 * 而此时整段数据本来就已经作废。
 */
void BSP_UART_Flush(void)
{
    rx_tail = rx_head;
}

/* 从队列里取一段交给HAL发送。没有待发内容或已经有人在发就什么都不做。
 * 主循环和发送完成中断都会调用它，所以"确认没人正在发"和"占住它"
 * 必须是一个整体，否则两边可能同时启动一次发送，同一段被发两遍。
 * 本工程HAL_UART_Transmit_IT只设置指针、状态和中断位，不等待数据发完。
 * 把这次短调用也放在临界区内，避免启动过程中被回调抢先修改发送状态。
 */
static void TxKick(void)
{
    if (tx_uart == NULL) return;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (tx_busy == 0U && tx_tail != tx_head)
    {
        uint16_t pending = (uint16_t)((tx_head - tx_tail) & TX_BUFFER_MASK);
        uint16_t to_end = (uint16_t)(TX_BUFFER_SIZE - tx_tail);

        uint16_t start = tx_tail;
        /* HAL要的是连续内存，一段最多发到缓冲区末尾，剩下的等发完再接着发 */
        uint16_t length = (pending < to_end) ? pending : to_end;
        tx_inflight_end = (uint16_t)((tx_tail + length) & TX_BUFFER_MASK);
        tx_busy = 1U;
        if (HAL_UART_Transmit_IT(tx_uart,
                                (const uint8_t *)&tx_buffer[start], length) != HAL_OK)
        {
            /* 启动失败不推进tail、不丢数据，由主循环下一轮重试。 */
            tx_busy = 0U;
        }
    }

    /* 恢复进入前的中断状态，不能无条件开中断。 */
    __set_PRIMASK(primask);
}

/* 只负责"整条放得下就复制进去"，不涉及丢弃计数。
 * 先确认放得下再复制：半条留在队列里会和后一条拼成假日志。
 */
static uint8_t TxEnqueue(const uint8_t *data, uint16_t length)
{
    if (tx_uart == NULL || data == NULL || length == 0U) return 0U;
    /* 比整个缓冲还长的消息永远放不下，直接拒绝，不做截断 */
    if (length >= TX_BUFFER_SIZE) return 0U;

    /* tx_tail只被中断推进，读到的值是保守的：中断刚释放的空间这轮不算，
     * 最多晚一轮用上，不会算多。
     */
    uint16_t used = (uint16_t)((tx_head - tx_tail) & TX_BUFFER_MASK);
    if (length > (uint16_t)(TX_BUFFER_SIZE - 1U - used)) return 0U;

    /* 使用局部下标复制，全部写完才发布head。
     * 否则TxCplt可能在复制一半时启动发送，把尚未提交的半条消息拿走。
     * 复制期间不用关中断，原有发送和接收仍能继续。
     */
    uint16_t head = tx_head;
    for (uint16_t i = 0U; i < length; i++)
    {
        tx_buffer[head] = data[i];
        head = (uint16_t)((head + 1U) & TX_BUFFER_MASK);
    }
    __DMB();
    tx_head = head;

    TxKick();
    return 1U;
}

uint8_t BSP_UART_Write(const uint8_t *data, uint16_t length)
{
    /* 无效调用不算队列溢出；空消息无需发送。 */
    if (tx_uart == NULL || data == NULL) return 0U;
    if (length == 0U) return 1U;
    if (TxEnqueue(data, length) != 0U) return 1U;

    /* 整条丢弃：队列里已经排好的内容不受影响。
     * 提示在这里不发，由BSP_UART_TxTick等空间恢复后补。
     */
    tx_drop_count++;
    return 0U;
}

void BSP_UART_TxTick(void)
{
    if (tx_uart == NULL) return;
    if (tx_drop_count != tx_drop_reported)
    {
        char notice[48];
        int length = snprintf(notice, sizeof(notice),
                              "TX OVERFLOW: %lu MESSAGES DROPPED\r\n",
                              (unsigned long)(tx_drop_count - tx_drop_reported));

        if (length > 0 && (size_t)length < sizeof(notice))
        {
            /* 提示走同一条队列，也必须整体放得下。只有入队成功才记账：
             * 若提前记账，这条提示再被丢掉时"丢了多少"就永远对不上了，
             * 而且每次重试都会把计数再抬高一次。
             */
            if (TxEnqueue((const uint8_t *)notice, (uint16_t)length) != 0U)
            {
                tx_drop_reported = tx_drop_count;
            }
        }
    }

    /* 启动失败或中断接力中断掉时，靠这里把队列重新推起来 */
    TxKick();
}

/* 中断上下文：只搬字节，不打印、不解析、不碰CAN，尽快返回。
 * HAL收满1字节后调用这里，必须立刻重新装载：
 * 不重新调用HAL_UART_Receive_IT，RXNE中断就停在这里，之后再也收不到数据。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != rx_uart)
    {
#if !defined(MOTOR_MANAGER_SELFTEST) && !defined(MOTOR_MANAGER_SIMTEST)
        if (huart->Instance == USART3)
        {
            RingForce_RxComplete(huart);
        }
        else
        {
            Force6D_RxComplete(huart);
        }
#endif
        return;
    }

    uint16_t next = (uint16_t)((rx_head + 1U) & RX_BUFFER_MASK);

    if (next != rx_tail)
    {
        rx_buffer[rx_head] = rx_it_byte;
        rx_head = next;
    }
    else
    {
        /* 缓冲满时丢弃最新字节，不能覆盖主循环还没取走的旧数据。
         * 累加计数让上层知道数据流已经断开，必须作废整块积压内容，
         * 否则被截断的命令会被当成完整指令执行。
         */
        rx_overflow_count++;
    }

    HAL_UART_Receive_IT(huart, &rx_it_byte, 1U);
}

/* 这一段确认发完，它占的内存此刻才真正释放，主循环才能覆写 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != tx_uart || tx_busy == 0U) return;

    tx_tail = tx_inflight_end;
    tx_busy = 0U;

    /* 缓冲里还有就立刻接力：少了这一步，剩下的数据会一直躺着没人发 */
    TxKick();
}

/* 溢出(ORE)在HAL里属于阻塞性错误：进入本回调之前，
 * HAL已经调用UART_EndRxTransfer关掉接收中断，并把RxState复位成READY。
 * 所以只清标志而不重新装载，接收就永久停在这里——现象是打印还正常，但再也收不到指令。
 *
 * 其他错误(PE/FE/NE)不会中止接收，此时RxState仍是BUSY_RX，
 * 重新装载会被HAL拒绝，因此只处理已经回到READY的情况。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != rx_uart)
    {
#if !defined(MOTOR_MANAGER_SELFTEST) && !defined(MOTOR_MANAGER_SIMTEST)
        if (huart->Instance == USART3)
        {
            RingForce_RxError(huart);
        }
        else
        {
            Force6D_RxError(huart);
        }
#endif
        return;
    }

    /* 本工程采用IT收发，HAL的ORE分支只结束RX，不结束TX。
     * 不得在接收错误里推进tx_tail，否则会丢弃尚未发送的日志。
     * PE/FE/NE也说明输入可能损坏，即使RX继续运行也通知应用丢弃输入。
     */
    rx_overflow_count++;

    if (huart->RxState == HAL_UART_STATE_READY)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(huart, &rx_it_byte, 1U);
    }
}
