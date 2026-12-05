#ifndef SPRING_DISPLACEMENT_H
#define SPRING_DISPLACEMENT_H

#include "stm32h7xx_hal.h"

void SpringDisplacement_Init(ADC_HandleTypeDef *adc);
void SpringDisplacement_Process(void);
void SpringDisplacement_HandleCommand(const char *args);

#endif
