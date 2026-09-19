#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "stm32h7xx_hal.h"

/* 设计约定：main仅负责硬件初始化与调度；本层只是串口文本前端——
 * 收字节、拼行、解释指令、把结果格式化输出，并维护发送队列。
 * STW驱动不反向调用本层或依赖USB/串口打印。
 *
 * 电机配置表、各节点运行数据、在线与反馈有效性判断、位置/速度启停状态机、
 * CAN收发与按节点分发、运动条件检查和运行异常监测全部由MotorManager持有，
 * 本层不保存也不修改任何电机运行状态，只拿它的状态副本和事件回调。
 *
 * 控制指令不再绕过管理模块直接调用电机发送函数；同步返回值只表示
 * "受理/拒绝及原因"，POSITION READY、IDLE CONFIRMED等异步结果走事件回调。
 * 单字符命令固定操作节点8，带ID的命令操作指定节点，不使用隐式选中状态。
 * 节点8在FDCAN1、节点1在FDCAN2；串口使用全局唯一的节点ID。
 * 暂不引入RTOS、PID或MIT算法，以便逐步验证已有功能。 */
HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can1,
                                 FDCAN_HandleTypeDef *can2,
                                 UART_HandleTypeDef *uart);
void MotorTest_Process(void);

#endif
