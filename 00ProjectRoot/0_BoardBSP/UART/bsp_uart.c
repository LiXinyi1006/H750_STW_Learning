#include "bsp_uart.h"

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
static volatile uint8_t rx_overflow;

HAL_StatusTypeDef BSP_UART_Start(UART_HandleTypeDef *uart)
{
    if (uart == NULL) return HAL_ERROR;

    rx_uart = uart;
    rx_head = 0U;
    rx_tail = 0U;
    rx_overflow = 0U;

    /* 调用之后收到的字节全部由中断搬进缓冲区，主循环不再直接读串口。
     * 如果这里失败，串口不会再有数据，必须让调用方知道。
     */
    return HAL_UART_Receive_IT(uart, &rx_it_byte, 1U);
}

uint8_t BSP_UART_Read(uint8_t *byte)
{
    if (byte == NULL || rx_head == rx_tail) return 0U;

    *byte = rx_buffer[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) & RX_BUFFER_MASK);
    return 1U;
}

uint8_t BSP_UART_TakeOverflow(void)
{
    uint8_t overflow = rx_overflow;
    rx_overflow = 0U;
    return overflow;
}

/* 中断上下文：只搬字节，不打印、不解析、不碰CAN，尽快返回。
 * HAL收满1字节后调用这里，必须立刻重新装载：
 * 不重新调用HAL_UART_Receive_IT，RXNE中断就停在这里，之后再也收不到数据。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != rx_uart) return;

    uint16_t next = (uint16_t)((rx_head + 1U) & RX_BUFFER_MASK);

    if (next != rx_tail)
    {
        rx_buffer[rx_head] = rx_it_byte;
        rx_head = next;
    }
    else
    {
        /* 缓冲满时丢弃最新字节，不能覆盖主循环还没取走的旧数据。
         * 置标记让上层丢掉正在拼的那一行，避免执行被截断的命令。
         */
        rx_overflow = 1U;
    }

    HAL_UART_Receive_IT(huart, &rx_it_byte, 1U);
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
    if (huart != rx_uart) return;
    if (huart->RxState != HAL_UART_STATE_READY) return;

    __HAL_UART_CLEAR_OREFLAG(huart);
    /* 溢出意味着确实丢过字节，当前这一行同样不可信 */
    rx_overflow = 1U;
    HAL_UART_Receive_IT(huart, &rx_it_byte, 1U);
}
