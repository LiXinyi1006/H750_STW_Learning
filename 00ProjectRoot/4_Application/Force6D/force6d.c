#include "force6d.h"
#include "bsp_uart.h"
#include "hkvl75.h"
#include <stdio.h>
#include <string.h>

#define RX_SIZE 512U
#define RX_MASK (RX_SIZE - 1U)
#define FRESH_MS 250U
#define STREAM_MS 50U

static UART_HandleTypeDef *sensor_uart;
static uint8_t rx_byte;
static volatile uint8_t queue[RX_SIZE];
static volatile uint16_t head, tail;
static volatile uint32_t gaps;
static uint32_t handled_gaps;
static Hkvl75Decoder decoder;
static float sample[HKVL75_CHANNELS];
static uint32_t rx_tick, frame_count, stream_tick;
static bool valid, streaming, last_fresh;

static void SendText(const char *text)
{
    BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

static bool Fresh(uint32_t now)
{
    return valid && gaps == handled_gaps && (uint32_t)(now - rx_tick) <= FRESH_MS;
}

Force6D_DataState Force6D_GetLinkState(uint32_t now)
{
    if (Fresh(now))
        return FORCE6D_FRESH;
    return frame_count != 0U ? FORCE6D_STALE : FORCE6D_WAITING;
}

static void ArmRx(void)
{
    if (sensor_uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U);
}

void Force6D_Init(UART_HandleTypeDef *uart)
{
    sensor_uart = uart;
    if (sensor_uart != NULL)
        ArmRx();
}

void Force6D_RxComplete(UART_HandleTypeDef *uart)
{
    if (uart != sensor_uart)
        return;
    uint16_t next = (head + 1U) & RX_MASK;
    if (next == tail)
        ++gaps;
    else
    {
        queue[head] = rx_byte;
        head = next;
    }
    ArmRx();
}

void Force6D_RxError(UART_HandleTypeDef *uart)
{
    if (uart != sensor_uart)
        return;
    ++gaps;
    ArmRx();
}

static void Publish(bool fresh)
{
    if (!fresh)
    {
        SendText("FORCE fresh=0\r\n");
        return;
    }
    char text[205];
    int count = snprintf(text, sizeof(text),
        "FORCE fresh=1 seq=%lu t_ms=%lu fx=%.8g fy=%.8g fz=%.8g mx=%.8g my=%.8g mz=%.8g\r\n",
        (unsigned long)frame_count, (unsigned long)rx_tick,
        (double)sample[0], (double)sample[1], (double)sample[2],
        (double)sample[3], (double)sample[4], (double)sample[5]);
    if (count > 0 && (size_t)count < sizeof(text))
        BSP_UART_Write((const uint8_t *)text, (uint16_t)count);
}

void Force6D_Poll(void)
{
    if (sensor_uart == NULL)
        return;
    uint32_t now = HAL_GetTick();
    if (gaps != handled_gaps)
    {
        handled_gaps = gaps;
        tail = head;
        decoder.length = 0U;
        valid = false;
    }
    if (valid && (uint32_t)(now - rx_tick) > FRESH_MS)
    {
        valid = false;
        decoder.length = 0U;
    }
    /* 中断搬运字节。每轮限制解析量，让主循环继续处理 CAN 和急停。 */
    for (unsigned i = 0; i < 96U && tail != head && gaps == handled_gaps; ++i)
    {
        uint8_t byte = queue[tail];
        tail = (tail + 1U) & RX_MASK;
        if (Hkvl75_Push(&decoder, byte, sample))
        {
            rx_tick = now;
            ++frame_count;
            valid = true;
        }
    }
    bool fresh = Fresh(now);
    if (streaming && ((uint32_t)(now - stream_tick) >= STREAM_MS || fresh != last_fresh))
    {
        stream_tick = now;
        last_fresh = fresh;
        Publish(fresh);
    }
}

void Force6D_HandleCommand(const char *args)
{
    uint32_t now = HAL_GetTick();
    if (strcmp(args, "STATUS") == 0)
    {
        char text[135];
        snprintf(text, sizeof(text),
                 "FORCE STATUS %s frames=%lu crc=%lu bad_value=%lu rx_gaps=%lu stream=%s\r\n",
                 Fresh(now) ? "ONLINE" : (frame_count != 0U ? "STALE" : "WAITING"),
                 (unsigned long)frame_count, (unsigned long)decoder.bad_crc,
                 (unsigned long)decoder.bad_value, (unsigned long)gaps, streaming ? "ON" : "OFF");
        SendText(text);
    }
    else if (strcmp(args, "STREAM ON") == 0)
    {
        streaming = true;
        stream_tick = now - STREAM_MS;
        SendText("FORCE STREAM ON\r\n");
    }
    else if (strcmp(args, "STREAM OFF") == 0)
    {
        streaming = false;
        SendText("FORCE STREAM OFF\r\n");
    }
    else
    {
        SendText("FORCE STATUS | FORCE STREAM ON | FORCE STREAM OFF\r\n");
    }
}
