#include "ring_force.h"
#include "ring_force_protocol.h"
#include "bsp_uart.h"

#include <stdio.h>
#include <string.h>

#define POLL_INTERVAL_MS 100U
#define REPLY_TIMEOUT_MS 50U
/* 2 ms 的毫秒计数差可能只经过约 1 ms，取 3 ms 覆盖 1.75 ms 帧间隔。 */
#define FRAME_GAP_MS 3U
#define FRESH_LIMIT_MS 250U

static UART_HandleTypeDef *ring_uart;
static uint8_t request[RING_FORCE_REQUEST_LEN];
static uint8_t rx_byte;

/* IRQ 组装报文，主循环短暂屏蔽 IRQ 取得快照。解码和打印都在主循环。 */
static volatile uint8_t rx_frame[RING_FORCE_REPLY_LEN];
static volatile uint8_t rx_length;
static volatile uint8_t rx_overflow;
static volatile uint8_t rx_error;
static volatile uint8_t waiting;
static volatile uint32_t last_rx_ms;

static uint32_t requested_ms;
static uint32_t sample_ms;
static uint32_t samples;
static uint32_t timeouts;
static uint32_t crc_errors;
static uint32_t frame_errors;
static uint32_t uart_errors;
static uint32_t exceptions;
static uint32_t tx_errors;
static uint8_t exception_code;
static uint8_t link_ok;
static uint8_t stream;
static uint8_t stream_was_fresh;
static int32_t channels[2];

static void Print(const char *text)
{
    (void)BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

static uint8_t IsFresh(uint32_t now)
{
    return link_ok && (uint32_t)(now - sample_ms) <= FRESH_LIMIT_MS;
}

static void PrintSample(uint32_t now)
{
    char line[108];
    if (!IsFresh(now))
    {
        Print("RING fresh=0\r\n");
        return;
    }
    (void)snprintf(line, sizeof(line),
                   "RING fresh=1 seq=%lu t_ms=%lu ch1_raw=%ld ch2_raw=%ld\r\n",
                   (unsigned long)samples, (unsigned long)sample_ms,
                   (long)channels[0], (long)channels[1]);
    Print(line);
}

void RingForce_Init(UART_HandleTypeDef *uart)
{
    ring_uart = uart;
    RingForce_BuildRequest(request);
    (void)HAL_UART_Receive_IT(ring_uart, &rx_byte, 1U);
}

void RingForce_RxComplete(UART_HandleTypeDef *uart)
{
    if (uart != ring_uart)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    if (waiting)
    {
        if (rx_length != 0U && (uint32_t)(now - last_rx_ms) >= FRAME_GAP_MS)
        {
            /* 已有内容后又出现帧间静默，不能把两段拼为一个应答。 */
            rx_overflow = 1U;
        }
        if (rx_length < RING_FORCE_REPLY_LEN)
        {
            rx_frame[rx_length++] = rx_byte;
        }
        else
        {
            rx_overflow = 1U;
        }
    }
    last_rx_ms = now;
    (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
}

void RingForce_RxError(UART_HandleTypeDef *uart)
{
    if (uart != ring_uart)
    {
        return;
    }
    rx_error = 1U;
    last_rx_ms = HAL_GetTick();
    if (uart->RxState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
    }
}

void RingForce_Poll(void)
{
    if (ring_uart == NULL)
    {
        return;
    }

    uint8_t frame[RING_FORCE_REPLY_LEN];
    uint8_t length = 0U;
    uint8_t overflow = 0U;
    uint8_t complete = 0U;
    uint8_t expired = 0U;
    uint8_t send = 0U;
    uint32_t received_ms = 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    uint8_t had_error = rx_error;
    rx_error = 0U;
    if (ring_uart->RxState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Receive_IT(ring_uart, &rx_byte, 1U);
    }
    uint8_t quiet = (uint32_t)(now - last_rx_ms) >= FRAME_GAP_MS;
    if (waiting)
    {
        complete = quiet && rx_length != 0U &&
                   (uint32_t)(last_rx_ms - requested_ms) < REPLY_TIMEOUT_MS;
        expired = (uint32_t)(now - requested_ms) >= REPLY_TIMEOUT_MS;
        if (complete || expired || had_error)
        {
            waiting = 0U;
            length = rx_length;
            overflow = rx_overflow;
            received_ms = last_rx_ms;
            for (uint8_t i = 0U; i < length; ++i)
            {
                frame[i] = rx_frame[i];
            }
        }
    }
    else if (quiet && (uint32_t)(now - requested_ms) >= POLL_INTERVAL_MS)
    {
        requested_ms = now;
        rx_length = 0U;
        rx_overflow = 0U;
        waiting = 1U;
        send = 1U;
    }
    __set_PRIMASK(primask);

    uint8_t new_sample = 0U;
    if (had_error)
    {
        ++uart_errors;
        link_ok = 0U;
    }
    else if (complete)
    {
        RingForce_Reply reply = overflow ? RING_REPLY_BAD_FRAME :
            RingForce_Decode(frame, length, channels, &exception_code);
        link_ok = reply == RING_REPLY_OK;
        switch (reply)
        {
            case RING_REPLY_OK:
                sample_ms = received_ms;
                ++samples;
                new_sample = 1U;
                break;
            case RING_REPLY_BAD_FRAME:
                ++frame_errors;
                break;
            case RING_REPLY_BAD_CRC:
                ++crc_errors;
                break;
            case RING_REPLY_EXCEPTION:
                ++exceptions;
                break;
        }
    }
    else if (expired)
    {
        ++timeouts;
        link_ok = 0U;
    }
    if (send && HAL_UART_Transmit_IT(ring_uart, request, RING_FORCE_REQUEST_LEN) != HAL_OK)
    {
        waiting = 0U;
        ++tx_errors;
        link_ok = 0U;
    }

    if (stream)
    {
        uint8_t fresh = IsFresh(now);
        if (new_sample || (stream_was_fresh && !fresh))
        {
            PrintSample(now);
        }
        stream_was_fresh = fresh;
    }
}

void RingForce_HandleCommand(const char *args)
{
    uint32_t now = HAL_GetTick();
    if (strcmp(args, "STATUS") == 0)
    {
        const char *state = IsFresh(now) ? "ONLINE" : (samples ? "STALE" : "WAITING");
        char line[176];
        (void)snprintf(line, sizeof(line),
                       "RING STATUS %s seq=%lu timeout=%lu crc=%lu frame=%lu uart=%lu tx=%lu exc=%lu last_exc=0x%02X stream=%s\r\n",
                       state, (unsigned long)samples, (unsigned long)timeouts,
                       (unsigned long)crc_errors, (unsigned long)frame_errors,
                       (unsigned long)uart_errors, (unsigned long)tx_errors,
                       (unsigned long)exceptions, (unsigned int)exception_code, stream ? "ON" : "OFF");
        Print(line);
        PrintSample(now);
    }
    else if (strcmp(args, "STREAM ON") == 0)
    {
        stream = 1U;
        stream_was_fresh = IsFresh(now);
        Print("RING STREAM ON\r\n");
        PrintSample(now);
    }
    else if (strcmp(args, "STREAM OFF") == 0)
    {
        stream = 0U;
        Print("RING STREAM OFF\r\n");
    }
    else
    {
        Print("RING STATUS | RING STREAM ON | RING STREAM OFF\r\n");
    }
}
