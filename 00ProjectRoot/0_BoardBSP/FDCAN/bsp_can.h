#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "stm32h7xx_hal.h"

/* 板级层只处理Classic CAN标准帧，不认识电机节点或命令。
 * 显式传入句柄，避免把模块绑定到全局hfdcan1。
 * length使用实际字节数0~8，不向上层暴露HAL的DLC编码。 */
typedef struct
{
    uint32_t id;
    uint8_t length;
    uint8_t data[8];
} BSP_CAN_Frame;

HAL_StatusTypeDef BSP_CAN_Start(FDCAN_HandleTypeDef *can);
/* 发送一帧，只负责入队，不代表对方已收到或执行。
 * 三种返回值的含义必须分开处理，上层据此决定重试还是报错：
 *   HAL_OK    ：已进入TX FIFO
 *   HAL_BUSY  ：TX FIFO暂时满，本帧没有发出去，稍后重发即可
 *   HAL_ERROR ：参数非法或外设未启动，重发不会成功
 */
HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                              const uint8_t *data, uint8_t length);
/* 远程请求不携带数据；expected_length 是期望回包的DLC。 */
HAL_StatusTypeDef BSP_CAN_RequestRemote(FDCAN_HandleTypeDef *can,
                                       uint32_t id, uint8_t expected_length);
/* 推进待发诊断请求的超时，即使串口已关闭采集也要调用。 */
void BSP_CAN_ServiceRemote(void);
/* HAL_BUSY表示当前没有报文；HAL_ERROR也用于拒绝不支持的帧格式。 */
HAL_StatusTypeDef BSP_CAN_Receive(FDCAN_HandleTypeDef *can, BSP_CAN_Frame *frame);

/* 发送队列是否已经排空：1表示TX FIFO里没有待发帧。
 * 上层用它判断"之前发出的帧是不是都出去了"，例如停止流程要等
 * 自己排在前面的闭环请求先离开队列，再去观察后续反馈。
 *
 * 和BSP_CAN_Send的关系：Send返回HAL_OK只说明帧进了队列，队列随后
 * 可能一直是满的；本函数看的就是队列本身，不发送任何帧。
 * 排空不等于对方收到或执行，更不等于电机已经停下。
 *
 * 句柄为NULL时返回0（当成"没有排空"，让上层继续等而不是误判成已完成）。
 */
uint8_t BSP_CAN_TxQueueDrained(FDCAN_HandleTypeDef *can);

#endif
