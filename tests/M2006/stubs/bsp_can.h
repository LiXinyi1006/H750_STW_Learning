#ifndef BSP_CAN_H
#define BSP_CAN_H
#include <stdint.h>
typedef struct { int unused; } FDCAN_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t id; uint8_t length; uint8_t data[8]; } BSP_CAN_Frame;
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *, uint32_t, const uint8_t *, uint8_t);
#endif
