#ifndef FORCE6D_H
#define FORCE6D_H

#include "main.h"

void Force6D_Init(UART_HandleTypeDef *uart);
void Force6D_Poll(void);
void Force6D_HandleCommand(const char *args);
void Force6D_RxComplete(UART_HandleTypeDef *uart);
void Force6D_RxError(UART_HandleTypeDef *uart);

#endif
