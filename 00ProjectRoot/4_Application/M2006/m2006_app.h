#ifndef M2006_APP_H
#define M2006_APP_H
#include "bsp_can.h"

/* 原STW节点4被移除；CAN1上的C610必须设成ID4。
 * 0x200同时控制C610/C620的ID1–4，另外三槽填0：本工程不得再有
 * 其它控制源/其它需独立出力的DJI电调占这三槽。STW的ID1–3不受影响。 */
#define M2006_ESC_ID 4U
typedef void (*M2006_Output)(const char *text);
HAL_StatusTypeDef M2006App_Init(FDCAN_HandleTypeDef *can, M2006_Output output);
void M2006App_NotifyHostAlive(void);
void M2006App_Process(void);
void M2006App_Stop(void);
void M2006App_PrintStatus(void);
void M2006App_HandleCommand(const char *args);
/* Recent valid C610 feedback for ID 4. */
uint8_t M2006App_IsOnline(uint32_t now);
/* S/R/X/STATUS 4兼容入口；只接收已经由调用方解析出的命令名。 */
int M2006App_HandleLegacy(const char *name, const char *args);
#endif
