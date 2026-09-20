#ifndef MOTOR_MANAGER_SIMTEST_H
#define MOTOR_MANAGER_SIMTEST_H

#include "stm32h7xx_hal.h"

/* 管理层的模拟测试入口，只在MOTOR_MANAGER_SIMTEST构建里编入。
 *
 * 它用假的板级CAN驱动管理模块：可以注入任意心跳和位置反馈，
 * 也可以让每一次发送都返回队列满。覆盖的是真机上难以稳定复现的场景——
 * 持续队列满、启动中途被取消、方向为-1时的换算——这些用串口测不出来，
 * 因为串口命令路径的拦截会先于管理层返回。
 *
 * 本构建不会让电机转动：假BSP_CAN一帧都不发，真实FDCAN外设也没有被启动。
 * 正因如此它必须默认关闭，且与正常固件互斥。
 *
 * 参数与另外两个应用入口保持一致，便于main.c三选一。
 */
HAL_StatusTypeDef MotorManagerSimTest_Init(FDCAN_HandleTypeDef *can1,
                                           FDCAN_HandleTypeDef *can2,
                                           UART_HandleTypeDef *uart);
void MotorManagerSimTest_Process(void);

#endif
