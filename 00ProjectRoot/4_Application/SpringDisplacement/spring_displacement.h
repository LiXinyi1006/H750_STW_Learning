#ifndef SPRING_DISPLACEMENT_H
#define SPRING_DISPLACEMENT_H

#include "stm32h7xx_hal.h"

void SpringDisplacement_Init(ADC_HandleTypeDef *adc);
void SpringDisplacement_Process(void);
void SpringDisplacement_HandleCommand(const char *args);

typedef enum
{
    DISP_ADC_FAILED,
    DISP_ADC_WAITING,
    DISP_ADC_STALE,
    DISP_ADC_SAMPLING
} SpringDisplacement_AdcState;

/* Checks whether both channels are being sampled. Wiring is not inferred. */
SpringDisplacement_AdcState SpringDisplacement_GetAdcState(uint32_t now);

#endif
