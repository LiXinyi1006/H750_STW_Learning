#include "motor_manager_selftest.h"
#include "motor_manager.h"
#include "bsp_uart.h"
#include <math.h>  /* NAN、INFINITY：构造非有限配置值 */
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
        case MOTOR_MGR_REJECTED_SPEED_LIMIT:  return "SPEED_LIMIT";
        case MOTOR_MGR_REJECTED_CONFIG:       return "CONFIG";
        case MOTOR_MGR_REJECTED_TARGET:       return "TARGET";
        case MOTOR_MGR_REJECTED_TX_BUSY:      return "TX_BUSY";
        case MOTOR_MGR_REJECTED_TX_ERROR:     return "TX_ERROR";
        case MOTOR_MGR_REJECTED_ESTOP:        return "ESTOP";
        case MOTOR_MGR_REJECTED_PROBE_RANGE:  return "PROBE_RANGE";
        case MOTOR_MGR_REJECTED_NO_HOLD:      return "NO_HOLD";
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
 * 配置表校验：纯函数，不碰管理模块、不碰CAN、不可能让电机转动
 *
 * 每个用例从一张合法表出发只改一个字段，这样失败时一定是那一项没被查到，
 * 而不是被别的错误先挡住。出错下标也一起比对：只报"配置错了"却指不出
 * 是第几台，现场还是得靠猜。
 * ------------------------------------------------------------------ */

/* 一张各项都合法的单条目模板，用例只改需要触发错误的那一项 */
static MotorConfig kGood;

static void ResetGood(void)
{
    kGood.node_id = 8U;
    kGood.bus_index = 0U;
    kGood.gear_ratio = 8.0f;
    kGood.direction = 1.0f;
    kGood.min_angle_deg = -30.0f;
    kGood.max_angle_deg = 30.0f;
    kGood.max_velocity_rev_s = 3.0f;
}

/* 每个校验用例：给一份被改坏的单条目配置，比对错误类型和出错下标 */
static void CheckConfigError(const char *label, MotorConfig_Error expected)
{
    uint8_t index = 0xFFU;
    MotorConfig_Error got = MotorConfig_Validate(&kGood, 1U, &index);

    Report(label, got, expected);
    Report("      index=0", index, 0);
}

/* 合法八节点表：ID全表唯一、通道都合法、其余字段用模板值。
 * 只用来验证校验和绑定，不要求现场真的接八台电机。
 */
static const MotorConfig kEightNodes[8] = {
    {1U, 1U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {2U, 0U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {3U, 1U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {4U, 0U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {5U, 1U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {6U, 0U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {7U, 1U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f},
    {8U, 0U, 8.0f, 1.0f, -30.0f,  30.0f, 3.0f}
};

/* 反向配置：方向-1，限位不对称且不含正区间，减速比也与默认不同。
 * 只用它验证校验通过和绑定映射；方向对角度换算的作用需要反馈，
 * 由SIMTEST构建覆盖。
 */
static const MotorConfig kReverseNode = {
    8U, 0U, 4.0f, -1.0f, -45.0f, 15.0f, 1.5f
};

static void RunConfigValidationTests(void)
{
    uint8_t index = 0xFFU;
    MotorConfig_Error got;

    TestPrint("\r\n== PHASE 1: CONFIG VALIDATION (pure, no CAN) ==\r\n");

    /* 合法：默认八节点表必须原样通过 */
    got = MotorConfig_Validate(g_motor_config,
                               MOTOR_CONFIG_DEFAULT_COUNT, &index);
    Report("1   default table valid", got, MOTOR_CONFIG_OK);
    Report("1   default count is 8", MOTOR_CONFIG_DEFAULT_COUNT, 8);

    /* 整张表的映射逐条比对：下标i的节点ID必须是i+1，
     * 总线必须是前四条0（FDCAN1）、后四条1（FDCAN2）。
     * 只比条数会漏掉"节点写对了、总线挂错了"——
     * 那正是这次改动里最容易出错的地方（现场已有的两台总线都换了）。
     */
    for (uint8_t i = 0U; i < MOTOR_CONFIG_DEFAULT_COUNT; i++)
    {
        char label[40];

        snprintf(label, sizeof(label), "1   idx%u node id", (unsigned int)i);
        Report(label, g_motor_config[i].node_id, (long)(i + 1U));

        snprintf(label, sizeof(label), "1   node%u bus", (unsigned int)(i + 1U));
        Report(label, g_motor_config[i].bus_index, (i < 4U) ? 0L : 1L);
    }

    /* 合法：八节点表 */
    got = MotorConfig_Validate(kEightNodes, 8U, &index);
    Report("2   eight nodes valid", got, MOTOR_CONFIG_OK);

    /* 合法：方向-1、限位不对称、减速比不同 */
    got = MotorConfig_Validate(&kReverseNode, 1U, &index);
    Report("3   direction -1 valid", got, MOTOR_CONFIG_OK);

    /* 空指针 */
    got = MotorConfig_Validate(NULL, 1U, &index);
    Report("4   NULL table", got, MOTOR_CONFIG_ERR_NULL);

    /* 数量越界：0和超过8都要拒绝 */
    ResetGood();
    got = MotorConfig_Validate(&kGood, 0U, &index);
    Report("5   count 0", got, MOTOR_CONFIG_ERR_COUNT);
    got = MotorConfig_Validate(&kGood,
                               (uint8_t)(MOTOR_CONFIG_MAX_NODES + 1U), &index);
    Report("6   count > 8", got, MOTOR_CONFIG_ERR_COUNT);

    /* 节点ID超出协议范围。用八节点表改最后一个，验证下标指向出错项 */
    {
        MotorConfig bad[8];
        memcpy(bad, kEightNodes, sizeof(bad));
        bad[7].node_id = (uint8_t)(MOTOR_CONFIG_NODE_ID_MAX + 1U);
        index = 0xFFU;
        got = MotorConfig_Validate(bad, 8U, &index);
        Report("7   node id 64", got, MOTOR_CONFIG_ERR_NODE_ID);
        Report("7   index points at 7", index, 7);
    }

    /* 节点ID重复：全局唯一才能按节点号定位 */
    {
        MotorConfig bad[2] = { kReverseNode, kReverseNode };
        index = 0xFFU;
        got = MotorConfig_Validate(bad, 2U, &index);
        Report("8   duplicate node id", got, MOTOR_CONFIG_ERR_NODE_DUP);
        Report("8   index points at 1", index, 1);
    }

    /* CAN通道越界：必须在索引句柄数组之前被挡住 */
    ResetGood();
    kGood.bus_index = MOTOR_CONFIG_BUS_COUNT;
    CheckConfigError("9   bus index 2", MOTOR_CONFIG_ERR_BUS);

    /* 减速比：零、负、NaN都拒绝 */
    ResetGood();
    kGood.gear_ratio = 0.0f;
    CheckConfigError("10  gear 0", MOTOR_CONFIG_ERR_GEAR);

    ResetGood();
    kGood.gear_ratio = -8.0f;
    CheckConfigError("11  gear negative", MOTOR_CONFIG_ERR_GEAR);

    ResetGood();
    kGood.gear_ratio = (float)NAN;
    CheckConfigError("12  gear NaN", MOTOR_CONFIG_ERR_GEAR);

    /* 方向：只允许+1或-1。0会把所有目标压成零点，必须拒绝 */
    ResetGood();
    kGood.direction = 0.0f;
    CheckConfigError("13  direction 0", MOTOR_CONFIG_ERR_DIRECTION);

    ResetGood();
    kGood.direction = -0.5f;
    CheckConfigError("14  direction -0.5", MOTOR_CONFIG_ERR_DIRECTION);

    /* 限位：颠倒、不含零点、非有限，全部拒绝 */
    ResetGood();
    kGood.min_angle_deg = 30.0f;
    kGood.max_angle_deg = -30.0f;
    CheckConfigError("15  limits swapped", MOTOR_CONFIG_ERR_ANGLE);

    ResetGood();
    kGood.min_angle_deg = 5.0f;
    kGood.max_angle_deg = 30.0f;
    CheckConfigError("16  limits exclude zero", MOTOR_CONFIG_ERR_ANGLE);

    ResetGood();
    kGood.max_angle_deg = (float)NAN;
    CheckConfigError("17  limit NaN", MOTOR_CONFIG_ERR_ANGLE);

    /* 速度上限：零、负、非有限都拒绝 */
    ResetGood();
    kGood.max_velocity_rev_s = 0.0f;
    CheckConfigError("18  speed limit 0", MOTOR_CONFIG_ERR_VELOCITY);

    ResetGood();
    kGood.max_velocity_rev_s = (float)INFINITY;
    CheckConfigError("19  speed limit inf", MOTOR_CONFIG_ERR_VELOCITY);

    /* 出参允许为NULL：只看结论的调用方不该被强制传一个用不到的变量 */
    ResetGood();
    got = MotorConfig_Validate(&kGood, 1U, NULL);
    Report("20  NULL out_index ok", got, MOTOR_CONFIG_OK);

    /* 出错时NULL出参也不能崩 */
    ResetGood();
    kGood.direction = 2.0f;
    got = MotorConfig_Validate(&kGood, 1U, NULL);
    Report("20  NULL out_index on error", got, MOTOR_CONFIG_ERR_DIRECTION);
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

    /* 力矩三条走的是新加的一条支路，最容易漏掉的就是就绪判断——
     * 它排在别的门控前面，漏了的话未就绪时返回值会变成BUSY或NEEDS_P，
     * 看上去像"参数不对"，而实际是模块根本没起来。
     */
    Report("A12a ProbeTorqueFF",
           MotorManager_ProbeTorqueFeedForward(8U, 0.5f, 300U),
           MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A12b StartTorqueMode",
           MotorManager_StartTorqueMode(8U, 0.5f, 300U, 2.0f),
           MOTOR_MGR_REJECTED_NOT_INIT);
    Report("A12c ClearTorque",
           MotorManager_ClearTorque(8U), MOTOR_MGR_REJECTED_NOT_INIT);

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
    Report("B2  GetNodeCount", MotorManager_GetNodeCount(), 8);
    Report("B3  GetNodeId(0)", MotorManager_GetNodeId(0U), 1);
    Report("B4  GetNodeId(7)", MotorManager_GetNodeId(7U), 8);
    /* 越界下标改成8。原来写的是2——表只有2条时它确实是第一个越界下标，
     * 表扩到8条之后下标2变成合法的（节点3），那条断言会一直通过，
     * 却再也测不到"越界要拒绝"。
     */
    Report("B5  GetNodeId(8)",
           MotorManager_GetNodeId(8U), MOTOR_MANAGER_INVALID_NODE);

    Report("B6  IsNodeConfigured(8)", MotorManager_IsNodeConfigured(8U), 1);
    Report("B7  IsNodeConfigured(1)", MotorManager_IsNodeConfigured(1U), 1);
    Report("B8  IsNodeConfigured(0)", MotorManager_IsNodeConfigured(0U), 0);
    /* 未配置的节点改成9。原来用的是5，现在节点5是配置表里的预留条目，
     * 查出来是1，那条断言会失败——但它本来要验的是"表外的节点查不到"。
     */
    Report("B9  IsNodeConfigured(9)", MotorManager_IsNodeConfigured(9U), 0);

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

    /* 既然默认表已经是8条，要撞到"数量超过节点数"这道检查，
     * count就得是9，数组也必须真的开够9个。原来传的是3配一个2元素数组——
     * 表只有2条时3确实超了、检查在循环之前就返回；表扩到8条之后
     * 3不再是超限值，那条断言会一路走到循环里读ok[2]，越界。
     */
    MotorManager_GroupTarget over[9] = {
        {1U, 10.0f}, {2U, 10.0f}, {3U, 10.0f}, {4U, 10.0f}, {5U, 10.0f},
        {6U, 10.0f}, {7U, 10.0f}, {8U, 10.0f}, {9U, 10.0f}
    };

    reason = MOTOR_MGR_ACCEPTED;
    sent = 9U;
    Report("B21 GROUP count 9>nodes",
           MotorManager_SetGroupPositions(over, 9U, &reason, &index, &sent),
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
    /* 8条配置里节点8已经登记过了，剩下的1–7各登记一次，所以是7。
     * 注意这里只数"新登记"的：已经处于停止中的返回ACCEPTED_ALREADY，不计入。
     */
    Report("B33 RequestStopAll schedules 7",
           MotorManager_RequestStopAll(), 7);
}

/* ------------------------------------------------------------------
 * 换一张配置表重新绑定
 *
 * 再次Init之前必须先把两条总线停掉：HAL_FDCAN_Start在State为BUSY时直接
 * 返回HAL_ERROR，不停就永远重新初始化不了。正常固件不会反复Init，
 * 所以管理层没有提供反初始化接口，这里直接调HAL——这是诊断构建独有的操作。
 * ------------------------------------------------------------------ */

static void StopBuses(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2)
{
    (void)HAL_FDCAN_Stop(can1);
    (void)HAL_FDCAN_Stop(can2);
}

static void RunEightNodeBindingTests(FDCAN_HandleTypeDef *can1,
                                     FDCAN_HandleTypeDef *can2)
{
    TestPrint("\r\n== PHASE C: REBIND WITH A LEGAL 8-NODE TABLE ==\r\n");

    StopBuses(can1, can2);

    Report("C1  reinit 8 nodes",
           MotorManager_InitWithConfig(kEightNodes, 8U, can1, can2), HAL_OK);
    Report("C2  IsReady", MotorManager_IsReady(), 1);
    Report("C3  GetNodeCount", MotorManager_GetNodeCount(), 8);

    /* 映射必须逐条对上，只比数量会漏掉"节点绑错总线"这类错误 */
    for (uint8_t i = 0U; i < 8U; i++)
    {
        MotorManager_Status status;
        char label[40];

        snprintf(label, sizeof(label), "C4  idx%u node id",
                 (unsigned int)i);
        Report(label, MotorManager_GetNodeId(i), kEightNodes[i].node_id);

        snprintf(label, sizeof(label), "C5  node%u bus",
                 (unsigned int)kEightNodes[i].node_id);

        if (MotorManager_GetStatus(kEightNodes[i].node_id, &status) !=
            MOTOR_MGR_ACCEPTED)
        {
            Report(label, -1, (long)kEightNodes[i].bus_index);
            continue;
        }

        Report(label, status.bus_index, kEightNodes[i].bus_index);
    }

    Report("C6  node 0 not configured",
           MotorManager_IsNodeConfigured(0U), 0);
    Report("C7  index 8 invalid",
           MotorManager_GetNodeId(8U), MOTOR_MANAGER_INVALID_NODE);
}

/* 非法配置必须在启动CAN和绑定电机之前就被挡住。
 * 通道越界那条尤其关键：校验若排在索引句柄数组之后，这里会越界读到
 * 不属于本模块的内存——现象是随机崩溃，不是一条干净的报错。
 */
static void RunBadConfigRejectTests(FDCAN_HandleTypeDef *can1,
                                    FDCAN_HandleTypeDef *can2)
{
    MotorConfig_Error error = MOTOR_CONFIG_OK;
    uint8_t index = 0xFFU;
    MotorConfig bad;
    MotorManager_Status status;

    TestPrint("\r\n== PHASE D: BAD CONFIG REJECTED BEFORE CAN ACCESS ==\r\n");

    ResetGood();
    bad = kGood;
    bad.bus_index = 9U;

    Report("D1  bad bus init fails",
           MotorManager_InitWithConfig(&bad, 1U, can1, can2), HAL_ERROR);
    Report("D2  stays not ready", MotorManager_IsReady(), 0);
    Report("D3  GetNodeCount 0", MotorManager_GetNodeCount(), 0);

    /* 结构化诊断：错误类型 + 出错配置项下标 */
    Report("D4  GetInitError reports",
           MotorManager_GetInitError(&error, &index), 1);
    Report("D4  error is BUS", error, MOTOR_CONFIG_ERR_BUS);
    Report("D4  error index 0", index, 0);

    /* 未就绪时控制接口一律拒绝，而且不能把节点0误认成一台电机 */
    Report("D5  GetStatus(8)",
           MotorManager_GetStatus(8U, &status), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("D6  GetStatus(0)",
           MotorManager_GetStatus(0U, &status), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("D7  StartVelocity",
           MotorManager_StartVelocity(8U, 1.0f), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("D8  RequestStop",
           MotorManager_RequestStop(8U), MOTOR_MGR_REJECTED_NOT_INIT);
    Report("D9  IsNodeConfigured(8)",
           MotorManager_IsNodeConfigured(8U), 0);

    /* 句柄为空不是配置表的问题：readiness同样是0，
     * 但GetInitError必须报"没有配置错误"，否则操作者会去改一张没问题的表。
     */
    Report("D10 NULL can init fails",
           MotorManager_InitWithConfig(kEightNodes, 8U, can1, NULL), HAL_ERROR);
    Report("D11 stays not ready", MotorManager_IsReady(), 0);
    Report("D12 no config error",
           MotorManager_GetInitError(&error, &index), 0);
}

/* 自检跑完把默认配置装回去，板上留一个能正常工作的状态 */
static void RestoreDefaultConfig(FDCAN_HandleTypeDef *can1,
                                 FDCAN_HandleTypeDef *can2)
{
    TestPrint("\r\n== PHASE E: RESTORE DEFAULT CONFIG ==\r\n");

    StopBuses(can1, can2);

    Report("E1  Init default",
           MotorManager_Init(can1, can2), HAL_OK);
    Report("E2  IsReady", MotorManager_IsReady(), 1);
    Report("E3  GetNodeCount", MotorManager_GetNodeCount(), 8);
    Report("E4  node at idx0", MotorManager_GetNodeId(0U), 1);
    Report("E5  node at idx7", MotorManager_GetNodeId(7U), 8);
    Report("E6  node 8 configured", MotorManager_IsNodeConfigured(8U), 1);
    Report("E7  node 1 configured", MotorManager_IsNodeConfigured(1U), 1);
}

/* ------------------------------------------------------------------
 * 急停锁存：只验管理层内部的那个标志，一帧都不发
 *
 * 这些用例能进自检，是因为急停的判据与电机状态无关：锁存期间四个入口
 * 一律先报急停。所以现场接了几台、电机处在什么状态都不影响断言——
 * 这和别的用例不一样，那些都要先构造出一个特定状态才能测。
 *
 * 板载按键本身在这里按不到（本阶段跑在Init里，主循环还没进），
 * "按键→锁存"那一段只能在实物上验；这里验的是锁存之后管理层的表现，
 * 以及解除之后它是否真的回到了按各自状态判断。
 * ------------------------------------------------------------------ */
static void RunEmergencyStopTests(void)
{
    TestPrint("\r\n== PHASE F: EMERGENCY STOP LATCH ==\r\n");

    Report("F1  not latched at start",
           MotorManager_IsEmergencyStopped(), 0);

    MotorManager_RequestEmergencyStop();

    Report("F2  latched", MotorManager_IsEmergencyStopped(), 1);

    /* 四个入口都要在各自的状态检查之前先报急停：急停期间那些条件
     * （没按P、没有零点、停止未确认）往往同时成立，随便挑一条先报出来
     * 会把操作者引到错的方向上。
     */
    Report("F3  StartPosition",
           MotorManager_StartPosition(1U), MOTOR_MGR_REJECTED_ESTOP);
    Report("F4  StartVelocity",
           MotorManager_StartVelocity(1U, 0.0f), MOTOR_MGR_REJECTED_ESTOP);
    Report("F5  SetPosition",
           MotorManager_SetPosition(1U, 0.0f), MOTOR_MGR_REJECTED_ESTOP);
    Report("F6  SetZero",
           MotorManager_SetZero(1U), MOTOR_MGR_REJECTED_ESTOP);

    /* 重复请求只该保持锁存，不该把状态翻回去，也不该再报一次事件 */
    MotorManager_RequestEmergencyStop();
    Report("F7  still latched", MotorManager_IsEmergencyStopped(), 1);

    MotorManager_ClearEmergencyStop();
    Report("F8  cleared", MotorManager_IsEmergencyStopped(), 0);

    /* 解除之后必须回到正常的检查顺序上，否则"解除"只是个说法。
     * 这里故意给一个超限速度：它必然停在速度上限那条检查上，
     * 于是同时证明了两件事——急停那道门真的开了，而且排在它后面的
     * 检查还在原来的次序上（放到急停之前就会先报SPEED_LIMIT）。
     * 超限是一帧都不发的拒绝，自检期间不可能让电机转起来。
     */
    Report("F9  normal checks resume",
           MotorManager_StartVelocity(1U, 99.0f), MOTOR_MGR_REJECTED_SPEED_LIMIT);
}

HAL_StatusTypeDef MotorManagerSelfTest_Init(FDCAN_HandleTypeDef *can1,
                                            FDCAN_HandleTypeDef *can2,
                                            UART_HandleTypeDef *uart)
{
    if (can1 == NULL || can2 == NULL || uart == NULL) return HAL_ERROR;

    /* 先开串口，下面才有地方输出结果 */
    if (BSP_UART_Start(uart) != HAL_OK) return HAL_ERROR;

    TestPrint("\r\n=== MOTOR MANAGER DIRECT-CALL SELFTEST ===\r\n");
    TestPrint("NO COMMAND IS SENT: NO MOTOR MOVES DURING THIS TEST\r\n");

    /* 配置校验是纯函数，可以最先跑，也必须在Init之前跑：
     * 它只判断一张表，不碰管理模块，不碰CAN。
     */
    RunConfigValidationTests();

    /* 阶段A必须在MotorManager_Init之前跑：静态存储的管理模块此时未就绪 */
    RunNotReadyTests();

    if (MotorManager_Init(can1, can2) != HAL_OK)
    {
        TestPrint("INIT FAILED: CAN bus start error\r\n");
        return HAL_ERROR;
    }

    RunReadyTests();
    RunEightNodeBindingTests(can1, can2);
    RunBadConfigRejectTests(can1, can2);
    RestoreDefaultConfig(can1, can2);

    /* 急停只能放在这里：它要求管理模块已经就绪（阶段D结束时故意是未就绪的），
     * 所以必须排在阶段E之后。
     *
     * 代价是它会调用RequestStopAll给八台登记停止流程，而这些登记只有
     * 再来一次Init才清得掉。本阶段是最后一个、且自检里没有任何地方推进
     * 状态机（MotorManagerSelfTest_Process是空的），登记就停在"已排队、
     * 未发送"上——一帧都发不出去，测试结束也不影响任何东西。
     */
    RunEmergencyStopTests();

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
