#ifndef FORCE6D_H
#define FORCE6D_H

#include "main.h"

void Force6D_Init(UART_HandleTypeDef *uart);
void Force6D_Poll(void);
void Force6D_HandleCommand(const char *args);
void Force6D_RxComplete(UART_HandleTypeDef *uart);
void Force6D_RxError(UART_HandleTypeDef *uart);

typedef enum
{
    FORCE6D_WAITING,
    FORCE6D_STALE,
    FORCE6D_FRESH
} Force6D_DataState;

/* A fresh frame has passed protocol validation and is within the RX timeout. */
Force6D_DataState Force6D_GetLinkState(uint32_t now);

#endif
