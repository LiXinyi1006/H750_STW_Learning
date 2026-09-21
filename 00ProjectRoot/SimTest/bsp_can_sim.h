#ifndef BSP_CAN_SIM_H
#define BSP_CAN_SIM_H

#include "bsp_can.h"

/* 模拟用的板级CAN实现，只在MOTOR_MANAGER_SIMTEST构建里替换掉真实的bsp_can.c。
 *
 * 它一帧都不往总线上发：不启动FDCAN外设，BSP_CAN_Send只把发送意图记下来
 * 就返回调用方指定的结果。这样就能构造出"发送队列永远满、但心跳一直正常"
 * 这类真实硬件上很难稳定复现的场景，而电机一根线都不会动。
 *
 * 用法上它是被测层的基础设施，不是被测层的一部分：
 * MotorManager只知道BSP_CAN_Send/Receive按契约返回，看不到下面的真假。
 */

/* 一次"发送意图"的记录。cmd是CAN ID低5位的命令字，
 * value是SET_VELOCITY/SET_POSITION这类带float负载的命令的负载值，
 * 其余命令记0。
 */
typedef struct
{
    uint8_t cmd;
    uint8_t node_id;
    uint8_t bus_index;
    float   value;
} SimCan_TxRecord;

/* 记录容量。超出的记录被丢弃并计入SimCan_Overflow。 */
#define SIM_CAN_LOG_CAPACITY 96U

/* 把两条总线的队列、发送结果和记录全部恢复成初始状态 */
void SimCan_Reset(void);

/* 登记一条总线句柄。真实bsp_can不需要这个，模拟层靠它把句柄映射回总线下标。
 * 登记后这条总线处于"未启动"状态，等BSP_CAN_Start把它置位；
 * 未登记或未启动的句柄，发送和排空查询都按真实版本的方式拒绝。
 */
void SimCan_RegisterBus(FDCAN_HandleTypeDef *can, uint8_t bus_index);

/* 设定后续BSP_CAN_Send的返回值（按总线下标）：
 *   HAL_OK   记录并"发送成功"
 *   HAL_BUSY 记录但算没发出去，模拟TX FIFO持续满
 *   HAL_ERROR记录并算真失败
 */
void SimCan_SetSendResult(uint8_t bus_index, HAL_StatusTypeDef result);

/* 设定BSP_CAN_TxQueueDrained的回答（按总线下标）：1=队列空，0=队列里还有帧。
 *
 * 它和SimCan_SetSendResult是两件事，必须分开控制。
 * BSP_CAN_Send返回HAL_OK只代表"报文进了队列"，队列里恰恰因此有东西，
 * 所以"发成功"推不出"排空了"——方向是相反的。
 * 绑在一起就没法验证停止流程里那段"命令已入队、但还没发完"的等待。
 *
 * 默认1（模拟层没有时间轴，认为帧发出去就离开队列）。
 * 要构造"一直发不完"，在请求停止之前把它设成0。
 */
void SimCan_SetTxQueueDrained(uint8_t bus_index, uint8_t drained);

/* 往指定总线的接收队列里放一帧，由MotorManager下一次Receive取走。
 * 队列满时返回0，调用方必须处理——丢帧会让用例静默失去覆盖。
 */
uint8_t SimCan_PushRx(uint8_t bus_index, uint32_t id,
                      const uint8_t *data, uint8_t length);

/* 清空两条总线的接收队列（不清发送记录，那个用SimCan_ClearLog）。
 * 用例之间队列里可能还压着没取走的帧，会在下一条用例里被取出来当成
 * 新反馈——比如把"从没出现过的节点"变成已经在线，让保护断言测成假的。
 */
void SimCan_ClearRx(void);

/* 发送记录查询。只有BSP_CAN_Send返回HAL_OK的那一次才算accepted——
 * 队列满的帧根本没出去，拿它当"已下发"会把用例测成假的。
 */
uint32_t SimCan_TxAcceptedCount(void);
const SimCan_TxRecord *SimCan_TxAccepted(uint32_t index);
void SimCan_ClearLog(void);

/* 记录溢出计数：非0说明有用例被静默丢掉了 */
uint32_t SimCan_LogOverflow(void);

/* 是否有一条指定命令字、指定负载的帧成功发出去过（浮点按容差比较） */
uint8_t SimCan_SentCommand(uint8_t cmd);
uint8_t SimCan_SentValue(uint8_t cmd, uint8_t node_id, float value);

/* 是否成功发过一条把指定节点切到axis_state的SET_AXIS_STATE帧。
 * 驱动启动流程时用它判断"闭环请求已经发出去了"，从而把模拟心跳
 * 从IDLE切到CLOSED_LOOP。
 */
uint8_t SimCan_SentAxisState(uint8_t node_id, uint8_t axis_state);

#endif
