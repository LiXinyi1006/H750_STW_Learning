#include "motor_manager_selftest.h"
#include "motor_manager.h"
#include "bsp_uart.h"
#include <stdio.h>
#include <string.h>

/* 自检是诊断流程，允许阻塞等串口排空：115200下每字节约86.8us，
 * 一行最多80字符约7ms，留10ms余量。
 */
#define TEST_LINE_DELAY_MS  10U

static uint16_t test_pass;
static uint16_t test_fail;

static void TestPrint(const char *text)
{
    BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
    BSP_UART_TxTick();
    HAL_Delay(TEST_LINE_DELAY_MS);
}

/* 逐条比对：actual与expected都用long承载，枚举和HAL状态直接强转。
 * 失败时把期望值和实际值都打出来，现场就能定位是哪一条守卫没生效。
 */
static void Report(const char *label, long actual, long expected)
{
    char text[96];
    int ok = (actual == expected);

    if (ok) test_pass++;
    else    test_fail++;

    snprintf(text, sizeof(text), "%-32s got=%-3ld want=%-3ld %s\r\n",
             label, actual, expected, ok ? "PASS" : "FAIL");
    TestPrint(text);
}

/* 返回码的可读名字，只在失败时用来补充说明，避免看数字猜含义 */
static const char *ResultName(MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_ACCEPTED:              return "ACCEPTED";
        case MOTOR_MGR_ACCEPTED_UPDATED:      return "ACCEPTED_UPDATED";
        case MOTOR_MGR_ACCEPTED_SENT:         return "ACCEPTED_SENT";
        case MOTOR_MGR_ACCEPTED_ALREADY:      return "ACCEPTED_ALREADY";
        case MOTOR_MGR_REJECTED_NOT_INIT:     return "NOT_INIT";
        case MOTOR_MGR_REJECTED_NODE:         return "NODE";
        case MOTOR_MGR_REJECTED_ARG:          return "ARG";
        case MOTOR_MGR_REJECTED_DUPLICATE:    return "DUPLICATE";
        case MOTOR_MGR_REJECTED_STOP_PENDING: return "STOP_PENDING";
        case MOTOR_MGR_REJECTED_OFFLINE:      return "OFFLINE";
        case MOTOR_MGR_REJECTED_BUSY:         return "BUSY";
        case MOTOR_MGR_REJECTED_RUNNING:      return "RUNNING";
        case MOTOR_MGR_REJECTED_POSITION_MODE:return "POSITION_MODE";
        case MOTOR_MGR_REJECTED_NOT_FRESH_IDLE:return "NOT_FRESH_IDLE";
        case MOTOR_MGR_REJECTED_AXIS_ERROR:   return "AXIS_ERROR";
        case MOTOR_MGR_REJECTED_NO_FEEDBACK:  return "NO_FEEDBACK";
        case MOTOR_MGR_REJECTED_MOVING:       return "MOVING";
        case MOTOR_MGR_REJECTED_NO_ZERO:      return "NO_ZERO";
        case MOTOR_MGR_REJECTED_NEEDS_P:      return "NEEDS_P";
        case MOTOR_MGR_REJECTED_NOT_READY:    return "NOT_READY";
        case MOTOR_MGR_REJECTED_RANGE:        return "RANGE";
        case MOTOR_MGR_REJECTED_CONFIG:       return "CONFIG";
        case MOTOR_MGR_REJECTED_TARGET:       return "TARGET";
        case MOTOR_MGR_REJECTED_TX_BUSY:      return "TX_BUSY";
        case MOTOR_MGR_REJECTED_TX_ERROR:     return "TX_ERROR";
        default:                              return "?";
    }
}

/* 断言的补充行：只在结果与期望不符时打印可读原因 */
static void ReportReason(const char *label, MotorManager_Result actual,
                         MotorManager_Result expected)
{
    if (actual == expected) return;

    char text[80];
    snprintf(text, sizeof(text), "    %s: %s (want %s)\r\n",
             label, ResultName(actual), ResultName(expected));
    TestPrint(text);
}

/* ------------------------------------------------------------------
 * 未就绪阶段：MotorManager_Init 之前
 * ------------------------------------------------------------------ */

static void RunNotReadyTests(void)
{
    MotorManager_Status status;
    MotorManager_Status probe = {0};

    TestPrint("\r\n== PHASE A: BEFORE Init (must be NOT INIT) ==\r\n");

    Report("A1  IsReady", MotorManager_IsReady(), 0);
    Report("A2  GetNodeCount", MotorManager_GetNodeCount(), 0);

    /* 关键：未就绪时绝不能返回节点号0，否则调用方会把它当成一台真电机 */
    Report("A3  GetNodeId(0) not 0",
           MotorManager_GetNodeId(0U), MOTOR_MANAGER_INVALID_NODE);

    Report("A4  IsNodeConfigured(0)", MotorManager_IsNodeConfigured(0U), 0);
    Report("A5  IsNodeConfigured(8)", MotorManager_IsNodeConfigured(8U), 0);

    Report("A6  GetStatus(0)",
           MotorManager_GetStatus(0U, &status), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A7  GetStatus(8)",
           MotorManager_GetStatus(8U, &status), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A8  GetStatus(8,NULL)",
           MotorManager_GetStatus(8U, NULL), MOTOR_MGR_REJECTED_ARG);

    Report("A9  StartPosition",
           MotorManager_StartPosition(8U), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A10 StartVelocity",
           MotorManager_StartVelocity(8U, 1.0f), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A11 SetZero",
           MotorManager_SetZero(8U), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A12 SetPosition",
           MotorManager_SetPosition(8U, 10.0f), MOTOR_MGR_REJECTED_NOT_INIT);

    /* 停止接口允许对离线节点下发，但未就绪时没有可用句柄，同样必须拒绝 */
    Report("A13 RequestStop",
           MotorManager_RequestStop(8U), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A14 RequestStopAll", MotorManager_RequestStopAll(), 0);
    Report("A15 DiagClearErrors",
           MotorManager_DiagClearErrors(8U), HAL_ERROR);
    Report("A16 AnyStopPending", MotorManager_AnyStopPending(), 0);

    MotorManager_GroupTarget targets[2] = {
        {8U, 10.0f},
        {1U, 10.0f}
    };
    MotorManager_Result reason = MOTOR_MGR_ACCEPTED;
    uint8_t index = 0U;
    uint8_t sent = 9U;

    MotorManager_GroupOutcome outcome = MotorManager_SetGroupPositions(
        targets, 2U, &reason, &index, &sent);

    Report("A17 GROUP outcome", outcome, MOTOR_MGR_GROUP_REJECTED);
    ReportReason("A17 GROUP reason", reason, MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A18 GROUP sent_count", sent, 0);

    /* 未就绪时Process必须直接返回：这里总线句柄还是NULL，
     * 少了就绪判断会当场踩空指针，所以这一条必须调用而不是只看代码。
     */
    MotorManager_Process();
    Report("A19 Process no-crash, IsReady", MotorManager_IsReady(), 0);

    /* 查询接口不能因为处于未就绪就写坏调用方的结构体 */
    (void)MotorManager_GetStatus(8U, &probe);
    Report("A20 GetStatus leaves out", probe.node_id, 0);
}

/* ------------------------------------------------------------------
 * 已就绪阶段：Init 之后、尚未收到任何反馈
 *
 * 此时MotorManager_Process还没被调用过，一条CAN帧都没收，
 * 所以所有节点必定是离线的，用例结果是确定的，不依赖电机是否上电。
 * ------------------------------------------------------------------ */

static void RunReadyTests(void)
{
    MotorManager_Status status;
    MotorManager_Result reason = MOTOR_MGR_ACCEPTED;
    uint8_t index = 0U;
    uint8_t sent = 9U;

    TestPrint("\r\n== PHASE B: AFTER Init, NO FEEDBACK (nodes offline) ==\r\n");

    Report("B1  IsReady", MotorManager_IsReady(), 1);
    Report("B2  GetNodeCount", MotorManager_GetNodeCount(), 2);
    Report("B3  GetNodeId(0)", MotorManager_GetNodeId(0U), 8);
    Report("B4  GetNodeId(1)", MotorManager_GetNodeId(1U), 1);
    Report("B5  GetNodeId(2)",
           MotorManager_GetNodeId(2U), MOTOR_MANAGER_INVALID_NODE);

    Report("B6  IsNodeConfigured(8)", MotorManager_IsNodeConfigured(8U), 1);
    Report("B7  IsNodeConfigured(1)", MotorManager_IsNodeConfigured(1U), 1);
    Report("B8  IsNodeConfigured(0)", MotorManager_IsNodeConfigured(0U), 0);
    Report("B9  IsNodeConfigured(5)", MotorManager_IsNodeConfigured(5U), 0);

    Report("B10 GetStatus(0)",
           MotorManager_GetStatus(0U, &status), MOTOR_MGR_REJECTED_NODE);
    Report("B11 GetStatus(8)",
           MotorManager_GetStatus(8U, &status), MOTOR_MGR_ACCEPTED);
    Report("B12 GetStatus(8).online", status.online, 0);

    /* 在线检查：补齐的两个接口必须和StartPosition一样拒绝离线节点 */
    Report("B13 StartVelocity offline",
           MotorManager_StartVelocity(8U, 1.0f), MOTOR_MGR_REJECTED_OFFLINE);
    Report("B14 SetZero offline",
           MotorManager_SetZero(8U), MOTOR_MGR_REJECTED_OFFLINE);
    Report("B15 StartPosition offline",
           MotorManager_StartPosition(8U), MOTOR_MGR_REJECTED_NOT_FRESH_IDLE);

    /* SetPosition的检查顺序沿用原实现：先零点、再运行标记，最后才是在线；
     * 此时零点还没设，所以先撞上NO_ZERO。
     */
    Report("B16 SetPosition offline",
           MotorManager_SetPosition(8U, 10.0f), MOTOR_MGR_REJECTED_NO_ZERO);

    /* GROUP重复节点：必须在发送任何帧之前整组拒绝。
     * 这里两台节点都是已配置但离线且未设零点的，如果重复检查没有排在
     * 逐台检查前面，返回的会是NO_ZERO/OFFLINE而不是DUPLICATE——
     * 所以这一组用例同时验证了"检查顺序"和"整组拒绝"。
     */
    MotorManager_GroupTarget dup[2] = {
        {8U, 10.0f},
        {8U, 5.0f}
    };

    reason = MOTOR_MGR_ACCEPTED;
    index = 9U;
    sent = 9U;

    MotorManager_GroupOutcome outcome = MotorManager_SetGroupPositions(
        dup, 2U, &reason, &index, &sent);

    Report("B17 GROUP dup outcome", outcome, MOTOR_MGR_GROUP_REJECTED);
    ReportReason("B17 GROUP dup reason", reason, MOTOR_MGR_REJECTED_DUPLICATE);
    Report("B18 GROUP dup fail_index", index, 1);
    Report("B19 GROUP dup sent_count", sent, 0);

    /* 参数非法：空数组、个数超上限，都必须在发送前拒绝 */
    MotorManager_GroupTarget ok[2] = {
        {8U, 10.0f},
        {1U, 10.0f}
    };

    reason = MOTOR_MGR_ACCEPTED;
    sent = 9U;
    Report("B20 GROUP count=0",
           MotorManager_SetGroupPositions(ok, 0U, &reason, &index, &sent),
           MOTOR_MGR_GROUP_REJECTED);
    ReportReason("B20 GROUP count=0 reason", reason, MOTOR_MGR_REJECTED_ARG);

    reason = MOTOR_MGR_ACCEPTED;
    sent = 9U;
    Report("B21 GROUP count>nodes",
           MotorManager_SetGroupPositions(ok, 3U, &reason, &index, &sent),
           MOTOR_MGR_GROUP_REJECTED);
    ReportReason("B21 GROUP count>nodes reason", reason,
                 MOTOR_MGR_REJECTED_ARG);
    Report("B22 GROUP count>nodes sent", sent, 0);

    /* 合法但节点离线：整组检查不通过，一帧都不发 */
    reason = MOTOR_MGR_ACCEPTED;
    sent = 9U;
    Report("B23 GROUP all-offline",
           MotorManager_SetGroupPositions(ok, 2U, &reason, &index, &sent),
           MOTOR_MGR_GROUP_REJECTED);
    Report("B24 GROUP all-offline sent", sent, 0);

    /* 总线诊断：已接管的总线started=1，越界下标返回ARG */
    MotorManager_BusStatus bus = {0};
    Report("B25 GetBusStatus(0)",
           MotorManager_GetBusStatus(0U, &bus), MOTOR_MGR_ACCEPTED);
    Report("B26 GetBusStatus(0).started", bus.started, 1);
    Report("B27 GetBusStatus(1)",
           MotorManager_GetBusStatus(1U, &bus), MOTOR_MGR_ACCEPTED);
    Report("B28 GetBusStatus(2)",
           MotorManager_GetBusStatus(2U, &bus), MOTOR_MGR_REJECTED_ARG);

    /* 停止接口刻意不做在线检查：离线也要能请求停止。
     * 放在最后，因为它会登记停止任务，改变后续用例看到的状态。
     */
    Report("B29 RequestStop offline OK",
           MotorManager_RequestStop(8U), MOTOR_MGR_ACCEPTED);
    Report("B30 RequestStop repeat",
           MotorManager_RequestStop(8U), MOTOR_MGR_ACCEPTED_ALREADY);
    Report("B31 StartVelocity stop-pending",
           MotorManager_StartVelocity(8U, 1.0f), MOTOR_MGR_REJECTED_STOP_PENDING);
    Report("B32 AnyStopPending", MotorManager_AnyStopPending(), 1);
    Report("B33 RequestStopAll schedules 1",
           MotorManager_RequestStopAll(), 1);
}

HAL_StatusTypeDef MotorManagerSelfTest_Init(FDCAN_HandleTypeDef *can1,
                                            FDCAN_HandleTypeDef *can2,
                                            UART_HandleTypeDef *uart)
{
    if (can1 == NULL || can2 == NULL || uart == NULL) return HAL_ERROR;

    /* 先开串口，下面才有地方输出结果 */
    if (BSP_UART_Start(uart) != HAL_OK) return HAL_ERROR;

    TestPrint("\r\n=== MOTOR MANAGER DIRECT-CALL SELFTEST ===\r\n");

    /* 阶段A必须在MotorManager_Init之前跑：静态存储的管理模块此时未就绪 */
    RunNotReadyTests();

    if (MotorManager_Init(can1, can2) != HAL_OK)
    {
        TestPrint("INIT FAILED: CAN bus start error\r\n");
        return HAL_ERROR;
    }

    RunReadyTests();

    char summary[80];
    snprintf(summary, sizeof(summary),
             "\r\nSELFTEST: %u PASS, %u FAIL\r\n",
             (unsigned int)test_pass, (unsigned int)test_fail);
    TestPrint(summary);
    TestPrint(test_fail == 0U
              ? "RESULT: ALL CHECKS PASSED\r\n"
              : "RESULT: FAILURES PRESENT - DO NOT TRUST MANAGER GUARDS\r\n");

    return HAL_OK;
}

void MotorManagerSelfTest_Process(void)
{
    /* 自检已在Init里同步跑完，主循环无需推进任何状态机 */
}
