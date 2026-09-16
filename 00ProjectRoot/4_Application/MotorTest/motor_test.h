#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "stm32h7xx_hal.h"

/* 设计约定：main仅负责硬件初始化与调度；测试应用拥有串口命令、
 * 零点和显示策略。STW驱动不反向调用本层或依赖USB/串口打印。
 * 后续扩展八节点时，在本层管理电机列表，复用同一个设备驱动。
 * 暂不引入RTOS、PID或MIT算法，以便逐步验证已有功能。 */
HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can, UART_HandleTypeDef *uart);
void MotorTest_Process(void);

#endif
