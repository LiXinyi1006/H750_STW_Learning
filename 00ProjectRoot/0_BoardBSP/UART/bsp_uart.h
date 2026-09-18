#ifndef BSP_UART_H
#define BSP_UART_H

#include "stm32h7xx_hal.h"

/* 板级串口接收层：中断负责收字节、存进环形缓冲，主循环按自己的节奏取走。
 * 只做搬运，不认识命令、不拼行、不打印，也不控制电机。
 *
 * 缓冲区大小决定"主循环被阻塞多久还不丢数据"：
 * 115200 8N1 下每字节约86.8us，1024字节约89ms，
 * 足以覆盖一次STATUS ALL之类的阻塞打印。
 *
 * 中断回调HAL_UART_RxCpltCallback/HAL_UART_ErrorCallback由本模块实现，
 * 内部按句柄判断是不是自己管的串口；以后增加第二路串口时在这里分发。
 */
HAL_StatusTypeDef BSP_UART_Start(UART_HandleTypeDef *uart);

/* 取一个已经收到的字节。返回1表示取到，返回0表示当前缓冲区为空。
 * 调用方每次只取有限个，避免一次性处理整屏粘贴内容而饿死其他任务。
 */
uint8_t BSP_UART_Read(uint8_t *byte);

/* 读取并清除"缓冲区曾经溢出"标记。
 * 返回1表示上次调用之后有字节被丢弃，调用方正在拼的那一行已经不完整，
 * 必须丢弃整行，而不是执行被截断的命令。
 */
uint8_t BSP_UART_TakeOverflow(void);

#endif
