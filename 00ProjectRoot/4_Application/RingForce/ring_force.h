#ifndef RING_FORCE_H
#define RING_FORCE_H

#include "stm32h7xx_hal.h"

void RingForce_Init(UART_HandleTypeDef *uart);
void RingForce_Poll(void);
void RingForce_HandleCommand(const char *args);
void RingForce_RxComplete(UART_HandleTypeDef *uart);
void RingForce_RxError(UART_HandleTypeDef *uart);

#endif
