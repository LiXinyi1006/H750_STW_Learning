#ifndef MOTOR_MANAGER_SELFTEST_H
#define MOTOR_MANAGER_SELFTEST_H

#include "stm32h7xx_hal.h"

/* 电机管理层的直接调用自检。
 *
 * 存在的理由：串口命令路径在HandleCommand/HandleGroup里已经有一层前置拦截
 * （节点是否配置、是否在线、是否停止未确认），那些拦截会先于管理层返回，
 * 于是"管理层的检查到底有没有生效"用串口根本测不出来。
 * 本模块不解析任何串口命令，直接调用MotorManager_* 并逐条比对返回码。
 *
 * 安全性：全部用例都是"应当被拒绝"的路径，不调用MotorManager_Process，
 * 因此不会让任何电机运动；只有RequestStop/RequestStopAll会登记停止任务
 *（停止是安全方向），而且不推进状态机就不会真正发帧。
 * 这不替代硬件验收，只用来确认管理层的守卫本身是否生效。
 *
 * 用法：在CMake里打开MOTOR_MANAGER_SELFTEST，main会把应用入口换成这里，
 * 启动后串口直接输出逐条PASS/FAIL和汇总，无需输入任何命令。
 */

/* 运行自检并打印结果，全部同步完成，不需要主循环配合。
 * 内部按顺序做三件事：
 *   1) 在MotorManager_Init之前检查"未就绪"行为；
 *   2) 调用MotorManager_Init；
 *   3) 检查"已就绪但尚无任何反馈"时的各接口返回码。
 * 返回HAL_OK表示串口启动成功（与用例是否全过无关，结果看串口输出）。
 */
HAL_StatusTypeDef MotorManagerSelfTest_Init(FDCAN_HandleTypeDef *can1,
                                            FDCAN_HandleTypeDef *can2,
                                            UART_HandleTypeDef *uart);

/* 自检已在Init里跑完，这里保持为空，只为与MotorTest_Process保持同样的调用形状，
 * 让main里的主循环不用分两套写法。
 */
void MotorManagerSelfTest_Process(void);

#endif
