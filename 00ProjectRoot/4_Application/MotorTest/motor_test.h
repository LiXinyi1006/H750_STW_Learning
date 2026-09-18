#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "stm32h7xx_hal.h"

/* 设计约定：main仅负责硬件初始化与调度；测试应用拥有串口命令、
 * 零点和显示策略。STW驱动不反向调用本层或依赖USB/串口打印。
 * 本层用motor_config表和MotorSlot数组管理节点8、1，复用同一套驱动。
 * 节点8在FDCAN1、节点1在FDCAN2；每台电机绑定自己的CAN句柄，
 * 发送时只用自己的总线。节点ID不是数组下标；收到的CAN帧按总线和ID匹配，
 * 零点与模式逐台保存。
 * 每台电机绑定所属CAN，控制流程复用；串口使用全局唯一的节点ID。
 * 单字符命令固定操作节点8，带ID的命令操作指定节点，不使用隐式选中状态。
 * 位置与速度的启动、停止都是分步状态机，不使用HAL_Delay；
 * 串口接收由中断写入缓冲区，但打印仍是阻塞发送，
 * 扩展八节点前需要把发送也改成非阻塞。
 * 暂不引入RTOS、PID或MIT算法，以便逐步验证已有功能。 */
HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can1,
                                 FDCAN_HandleTypeDef *can2,
                                 UART_HandleTypeDef *uart);
void MotorTest_Process(void);

#endif
