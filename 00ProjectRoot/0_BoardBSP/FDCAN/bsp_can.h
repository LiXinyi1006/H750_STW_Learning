#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "stm32h7xx_hal.h"

/* 板级层只处理Classic CAN标准数据帧，不认识电机节点或命令。
 * 显式传入句柄，避免把模块绑定到全局hfdcan1。
 * length使用实际字节数0~8，不向上层暴露HAL的DLC编码。 */
typedef struct
{
    uint32_t id;
    uint8_t length;
    uint8_t data[8];
} BSP_CAN_Frame;

HAL_StatusTypeDef BSP_CAN_Start(FDCAN_HandleTypeDef *can);
HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                              const uint8_t *data, uint8_t length);
/* HAL_BUSY表示当前没有报文；HAL_ERROR也用于拒绝不支持的帧格式。 */
HAL_StatusTypeDef BSP_CAN_Receive(FDCAN_HandleTypeDef *can, BSP_CAN_Frame *frame);

#endif
