#include "spring_displacement.h"
#include "bsp_uart.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SAMPLE_PERIOD_MS 50U
#define CONVERSION_TIMEOUT_MS 5U
#define SAMPLE_FRESH_MS 200U
#define MIN_CAL_COUNTS 16
#define TR11_RANGE_MM 50.0f

enum { LEFT, RIGHT, CHANNEL_COUNT };

typedef enum
{
    ADC_IDLE,
    ADC_WAIT_LEFT,
    ADC_WAIT_RIGHT,
    ADC_PAIR_READY,
    ADC_PAIR_ERROR
} PairState;

static ADC_HandleTypeDef *sensor_adc;
static volatile PairState pair_state;
/* 这对值由中断写入。主循环只有收到完整的一对结果后才读取。 */
static volatile uint16_t adc_counts[CHANNEL_COUNT];
static uint16_t sample[CHANNEL_COUNT];
static uint16_t zero_counts[CHANNEL_COUNT];
static float mm_per_count[CHANNEL_COUNT];
static uint32_t requested_at, sample_at, sequence, errors;
static bool have_sample, have_zero, streaming;

static void SendText(const char *text)
{
    (void)BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

static bool SampleFresh(uint32_t now)
{
    return have_sample && (uint32_t)(now - sample_at) <= SAMPLE_FRESH_MS;
}

SpringDisplacement_AdcState SpringDisplacement_GetAdcState(uint32_t now)
{
    if (sensor_adc == NULL)
        return DISP_ADC_FAILED;
    if (SampleFresh(now))
        return DISP_ADC_SAMPLING;
    return have_sample ? DISP_ADC_STALE : DISP_ADC_WAITING;
}

static void FormatMm(char *text, size_t size, unsigned channel)
{
    if (!have_zero || mm_per_count[channel] == 0.0f)
    {
        snprintf(text, size, "NA");
        return;
    }
    int32_t delta = (int32_t)sample[channel] - (int32_t)zero_counts[channel];
    snprintf(text, size, "%.3f", (double)((float)delta * mm_per_count[channel]));
}

static void Publish(uint32_t now)
{
    char text[184];
    if (SampleFresh(now))
    {
        char left_mm[16], right_mm[16];
        FormatMm(left_mm, sizeof(left_mm), LEFT);
        FormatMm(right_mm, sizeof(right_mm), RIGHT);
        snprintf(text, sizeof(text),
                 "DISP fresh=1 seq=%lu t_ms=%lu left_raw=%u right_raw=%u "
                 "left_mm=%s right_mm=%s zero=%u errors=%lu stream=%s\r\n",
                 (unsigned long)sequence, (unsigned long)sample_at,
                 (unsigned int)sample[LEFT], (unsigned int)sample[RIGHT],
                 left_mm, right_mm, (unsigned int)have_zero,
                 (unsigned long)errors, streaming ? "ON" : "OFF");
    }
    else
    {
        snprintf(text, sizeof(text), "DISP fresh=0 state=%s errors=%lu stream=%s\r\n",
                 sensor_adc == NULL ? "ADC_CAL_FAILED" : (have_sample ? "STALE" : "WAITING"),
                 (unsigned long)errors, streaming ? "ON" : "OFF");
    }
    SendText(text);
}

void SpringDisplacement_Init(ADC_HandleTypeDef *adc)
{
    /* 这是 ADC 外设校准。机械零点和 mm 标定由串口命令单独设置。 */
    if (HAL_ADCEx_Calibration_Start(adc, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) == HAL_OK)
        sensor_adc = adc;
    requested_at = HAL_GetTick() - SAMPLE_PERIOD_MS;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc != sensor_adc)
        return;

    /* EOC 每路触发一次。EOS 只在右路结束时置位，用于防止左右错位。 */
    bool end_of_pair = __HAL_ADC_GET_FLAG(adc, ADC_FLAG_EOS) != 0U;
    bool overrun = __HAL_ADC_GET_FLAG(adc, ADC_FLAG_OVR) != 0U;
    uint16_t counts = (uint16_t)HAL_ADC_GetValue(adc);
    if (!overrun && !end_of_pair && pair_state == ADC_WAIT_LEFT)
    {
        adc_counts[LEFT] = counts;
        pair_state = ADC_WAIT_RIGHT;
    }
    else if (!overrun && end_of_pair && pair_state == ADC_WAIT_RIGHT)
    {
        adc_counts[RIGHT] = counts;
        pair_state = ADC_PAIR_READY;
    }
    else if (pair_state == ADC_WAIT_LEFT || pair_state == ADC_WAIT_RIGHT)
    {
        pair_state = ADC_PAIR_ERROR;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc == sensor_adc && pair_state != ADC_IDLE)
        pair_state = ADC_PAIR_ERROR;
}

void SpringDisplacement_Process(void)
{
    if (sensor_adc == NULL)
        return;

    uint32_t now = HAL_GetTick();
    PairState state = pair_state;
    if (state == ADC_PAIR_READY)
    {
        sample[LEFT] = adc_counts[LEFT];
        sample[RIGHT] = adc_counts[RIGHT];
        sample_at = requested_at;
        ++sequence;
        have_sample = true;
        pair_state = ADC_IDLE;
        if (streaming)
            Publish(now);
    }
    else if (state == ADC_PAIR_ERROR ||
             (state != ADC_IDLE && (uint32_t)(now - requested_at) >= CONVERSION_TIMEOUT_MS))
    {
        pair_state = ADC_IDLE;
        ++errors;
        if (streaming)
            SendText("DISP fresh=0 state=ADC_PAIR_ERROR\r\n");
    }

    /* 启动后立即返回。ADC 中断接收结果，主循环继续处理电机和 CAN。 */
    if ((uint32_t)(now - requested_at) >= SAMPLE_PERIOD_MS)
    {
        requested_at = now;
        pair_state = ADC_WAIT_LEFT;
        if (HAL_ADC_Start_IT(sensor_adc) != HAL_OK)
            pair_state = ADC_PAIR_ERROR;
    }
}

static void Calibrate(unsigned channel, const char *text)
{
    char *end;
    float applied_mm = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(applied_mm) ||
        fabsf(applied_mm) < 0.5f || fabsf(applied_mm) > TR11_RANGE_MM)
    {
        SendText("DISP CAL REJECTED: ENTER A SIGNED DISPLACEMENT 0.5..50 mm\r\n");
        return;
    }
    if (!have_zero || !SampleFresh(HAL_GetTick()))
    {
        SendText("DISP CAL REJECTED: ZERO AND FRESH ADC SAMPLE REQUIRED\r\n");
        return;
    }
    int32_t delta = (int32_t)sample[channel] - (int32_t)zero_counts[channel];
    if (delta > -MIN_CAL_COUNTS && delta < MIN_CAL_COUNTS)
    {
        SendText("DISP CAL REJECTED: ADC CHANGE TOO SMALL\r\n");
        return;
    }
    /* 保留符号。同一机械压缩方向在两侧可能分别表现为计数增大、减小。 */
    mm_per_count[channel] = applied_mm / (float)delta;
    SendText(channel == LEFT ? "DISP CAL LEFT OK\r\n" : "DISP CAL RIGHT OK\r\n");
}

void SpringDisplacement_HandleCommand(const char *args)
{
    uint32_t now = HAL_GetTick();
    if (strcmp(args, "STATUS") == 0)
        Publish(now);
    else if (strcmp(args, "STREAM ON") == 0)
    {
        streaming = true;
        SendText("DISP STREAM ON\r\n");
        if (!SampleFresh(now))
            Publish(now);
    }
    else if (strcmp(args, "STREAM OFF") == 0)
    {
        streaming = false;
        SendText("DISP STREAM OFF\r\n");
    }
    else if (strcmp(args, "ZERO") == 0)
    {
        if (!SampleFresh(now))
        {
            SendText("DISP ZERO REJECTED: FRESH ADC SAMPLE REQUIRED\r\n");
            return;
        }
        zero_counts[LEFT] = sample[LEFT];
        zero_counts[RIGHT] = sample[RIGHT];
        have_zero = true;
        SendText("DISP ZERO OK\r\n");
    }
    else if (strncmp(args, "CAL LEFT ", 9U) == 0)
        Calibrate(LEFT, args + 9U);
    else if (strncmp(args, "CAL RIGHT ", 10U) == 0)
        Calibrate(RIGHT, args + 10U);
    else
        SendText("DISP STATUS | DISP STREAM ON/OFF | DISP ZERO | DISP CAL LEFT/RIGHT <mm>\r\n");
}
