#include "motor_manager_simtest.h"
#include "motor_manager.h"
#include "bsp_can_sim.h"
#include "bsp_uart.h"
#include "stw_motor.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 模拟测试：用假的总线驱动真实的管理模块。
 *
 * 覆盖的都是"真机上不好复现、串口又测不出来"的那几条：
 *   1. 方向为-1时，目标换算和反馈换算必须用同一个方向
 *   2. 速度超过配置上限：拒绝，且一帧速度都没发出去
 *   3. 发送队列持续满、心跳一直正常：启动必须在总超时后取消，不无限重试
 *   4. 启动途中请求停止：那条启动流程此后不会再把电机开起来
 *   5. 位置启动同样受总超时约束
 *   6. 方向为-1时，速度的下发值和事件提示指向同一个关节方向，
 *      运行中反向调速同样换算正确，调速发不出去时不更新已下发记录
 *   7. 停止流程要等"队列排空"和"更新过的心跳"两件事，缺一不可
 *   8. 队列始终排不空：停止总超时后如实报未确认，不冒充停机成功；
 *      此后四个启动/下发入口继续被挡住，队列恢复后重试停止仍能成功
 *   9. "已下发记录"只记真的入队成功的目标：启动请求被接受、
 *      但目标帧一直没发出去时，记录保持旧值；启动流程里那帧
 *      保护性的零速度也不算目标
 *
 * 用例之间靠"先停下来再开下一条"衔接：每条启动都会占用运行标记，
 * 不先退出闭环的话下一条会被POSITION_MODE或BUSY挡下，
 * 测出来的就不是它自己的那件事了。
 *
 * 时间用的是真实HAL_GetTick：总超时是3秒的墙钟时间，只有真的等够3秒
 * 才能证明"它会超时"，伪造时钟只会证明伪造得对。
 */

#define TEST_NODE_ID        8U
#define TEST_BUS_INDEX      0U

/* 等待类用例的安全上限：超过就判定为"没有停下来"，用例失败而不是挂死 */
#define WAIT_BOUND_MS       12000U

/* 启动总超时是3秒。下限按3秒判，上限留出主循环和外设的余量，
 * 但必须远小于WAIT_BOUND_MS，否则"不无限重试"就成了空话。
 */
#define TOTAL_TIMEOUT_MS    3000U
#define TOTAL_TIMEOUT_MAX   6000U

/* 停止总超时是2秒（motor_manager.c的STOP_TOTAL_TIMEOUT_MS）。
 * 改那边就要改这里，否则用例会在"该不该超时"上给出相反的结论。
 */
#define STOP_TIMEOUT_MS     2000U
#define STOP_TIMEOUT_MAX    4500U

#define EPSILON             1e-3f

/* 被测配置：方向-1、减速比8，与默认表的区别只在方向，
 * 这样换算结果能直接和默认方向对照着看。
 */
static const MotorConfig sim_config[1] = {
    {
        .node_id            = TEST_NODE_ID,
        .bus_index          = TEST_BUS_INDEX,
        .gear_ratio         = 8.0f,
        .direction          = -1.0f,
        .min_angle_deg      = -30.0f,
        .max_angle_deg      = 30.0f,
        .max_velocity_rev_s = 3.0f
    }
};

static uint16_t test_pass;
static uint16_t test_fail;

static void TestPrint(const char *text)
{
    BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
    BSP_UART_TxTick();
    HAL_Delay(10U);
}

static void Report(const char *label, long actual, long expected)
{
    char text[96];
    int ok = (actual == expected);

    if (ok) test_pass++;
    else    test_fail++;

    snprintf(text, sizeof(text), "%-34s got=%-8ld want=%-8ld %s\r\n",
             label, actual, expected, ok ? "PASS" : "FAIL");
    TestPrint(text);
}

/* 浮点断言：换算结果不可能精确相等，按容差比。
 * 失败时把两个值都打出来，便于直接判断是方向错了还是减速比错了。
 */
static void ReportFloat(const char *label, float actual, float expected)
{
    char text[112];
    int ok = (fabsf(actual - expected) <= EPSILON);

    if (ok) test_pass++;
    else    test_fail++;

    snprintf(text, sizeof(text), "%-34s got=%-8.4f want=%-8.4f %s\r\n",
             label, (double)actual, (double)expected, ok ? "PASS" : "FAIL");
    TestPrint(text);
}

static void ReportNote(const char *label, const char *note)
{
    char text[128];
    snprintf(text, sizeof(text), "    %s: %s\r\n", label, note);
    TestPrint(text);
}

/* ------------------------------------------------------------------
 * 帧注入
 * ------------------------------------------------------------------ */

/* 心跳帧：data[0..3]是axis_error，data[4]是axis_state，data[5]是flags。
 * 节点号和命令字一起编码在CAN ID里，与真实驱动器一致。
 *
 * 长度必须是8：Motor_ParseFrame只认满8字节的帧，其余一律丢弃，
 * 而且丢得没有声音——电机就一直离线，后面所有用例跟着一起失败。
 * 这里是迁就真实解析器，不是反过来把解析器放宽。
 */
static void InjectHeartbeat(uint8_t node_id, uint8_t axis_state)
{
    uint8_t data[8] = {0};
    data[4] = axis_state;

    if (SimCan_PushRx(TEST_BUS_INDEX,
                      ((uint32_t)node_id << 5U) | STW_CMD_HEARTBEAT,
                      data, 8U) == 0U)
    {
        ReportNote("RX QUEUE FULL", "heartbeat dropped");
    }
}

/* 编码器反馈帧：data[0..3]是位置（电机轴转数），data[4..7]是速度，
 * 两者都是驱动器原始含义，不带方向。
 */
static void InjectEncoder(uint8_t node_id, float position_rev,
                          float velocity_rev_s)
{
    uint8_t data[8];

    memcpy(data, &position_rev, sizeof(float));
    memcpy(data + 4, &velocity_rev_s, sizeof(float));

    if (SimCan_PushRx(TEST_BUS_INDEX,
                      ((uint32_t)node_id << 5U) | STW_CMD_ENCODER_ESTIMATES,
                      data, 8U) == 0U)
    {
        ReportNote("RX QUEUE FULL", "encoder frame dropped");
    }
}

/* ------------------------------------------------------------------
 * 事件记录：主循环上下文里被同步回调，只置标记不做别的
 * ------------------------------------------------------------------ */

static uint8_t saw_position_ready;
static uint8_t saw_speed_ready;
static uint8_t saw_position_timeout_total;
static uint8_t saw_position_timeout_closed_loop;
static uint8_t saw_speed_timeout_total;
static uint8_t saw_speed_timeout_closed_loop;

/* 停止流程的三个节点：命令入队、确认停止、超时未确认 */
static uint8_t saw_idle_enqueued;
static uint8_t saw_idle_confirmed;
static uint8_t saw_stop_unconfirmed;

/* SPEED_READY带的两个速度值：一个应当是操作者请求的关节方向，
 * 一个应当是驱动器实际收到的值。方向为-1时两者符号相反。
 */
static float ready_joint_rev_s;
static float ready_driver_rev_s;

static void OnEvent(MotorManager_Event event,
                    const MotorManager_EventInfo *info, void *user)
{
    (void)user;

    switch (event)
    {
        case MOTOR_MGR_EVENT_POSITION_READY:
            saw_position_ready = 1U;
            break;

        case MOTOR_MGR_EVENT_SPEED_READY:
            saw_speed_ready = 1U;
            ready_joint_rev_s = info->velocity_rev_s;
            ready_driver_rev_s = info->velocity_driver_rev_s;
            break;

        case MOTOR_MGR_EVENT_POSITION_START_TIMEOUT:
            if (info->abort_reason == MOTOR_MGR_ABORT_TOTAL_TIMEOUT)
                saw_position_timeout_total = 1U;
            else
                saw_position_timeout_closed_loop = 1U;
            break;

        case MOTOR_MGR_EVENT_SPEED_START_TIMEOUT:
            if (info->abort_reason == MOTOR_MGR_ABORT_TOTAL_TIMEOUT)
                saw_speed_timeout_total = 1U;
            else
                saw_speed_timeout_closed_loop = 1U;
            break;

        case MOTOR_MGR_EVENT_IDLE_ENQUEUED:
            saw_idle_enqueued = 1U;
            break;

        case MOTOR_MGR_EVENT_IDLE_CONFIRMED:
            saw_idle_confirmed = 1U;
            break;

        case MOTOR_MGR_EVENT_STOP_UNCONFIRMED:
            saw_stop_unconfirmed = 1U;
            break;

        default:
            break;
    }
}

static void ClearEvents(void)
{
    saw_position_ready = 0U;
    saw_speed_ready = 0U;
    saw_position_timeout_total = 0U;
    saw_position_timeout_closed_loop = 0U;
    saw_speed_timeout_total = 0U;
    saw_speed_timeout_closed_loop = 0U;
    saw_idle_enqueued = 0U;
    saw_idle_confirmed = 0U;
    saw_stop_unconfirmed = 0U;
    ready_joint_rev_s = 0.0f;
    ready_driver_rev_s = 0.0f;
}

/* ------------------------------------------------------------------
 * 推进
 * ------------------------------------------------------------------ */

/* 推进管理模块，期间持续注入心跳和位置反馈。
 * 反馈是必须的：没有新反馈，位置目标会被NO_FEEDBACK挡住，
 * 用例就测不到换算那一步。
 */
static void Pump(uint32_t ms, uint8_t axis_state, float position_rev)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        InjectHeartbeat(TEST_NODE_ID, axis_state);
        InjectEncoder(TEST_NODE_ID, position_rev, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* 把节点推到某条启动流程走完：先按IDLE回复心跳（否则启动流程会因为
 * "进入闭环前驱动器不在IDLE"中止），等闭环请求真的发出去了，
 * 再按CLOSED_LOOP回复下一次心跳，让流程收到确认。
 *
 * 这里用发送记录判断该切状态了，而不是靠延时猜——猜错的话用例会变成
 * 偶尔通过偶尔失败，那比直接失败更难查。
 *
 * flag指向saw_position_ready或saw_speed_ready：两条启动流程的步骤和
 * 完成事件都不一样，但"等它变成真"这件事是一样的，判断条件由调用方给。
 */
static uint32_t PumpUntil(uint8_t *flag, float position_rev)
{
    uint32_t begin = HAL_GetTick();

    while (*flag == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= WAIT_BOUND_MS) break;

        InjectHeartbeat(TEST_NODE_ID,
                        SimCan_SentAxisState(TEST_NODE_ID,
                                             STW_STATE_CLOSED_LOOP) != 0U
                            ? STW_STATE_CLOSED_LOOP : STW_STATE_IDLE);
        InjectEncoder(TEST_NODE_ID, position_rev, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    return (uint32_t)(HAL_GetTick() - begin);
}

/* 只推进管理模块，一帧都不注入。
 *
 * 用来构造"没有新心跳就到了"的那种等待：停止流程要求确认用的心跳必须
 * 比命令发出时那一条更新，靠继续喂心跳就验证不了这一点——喂了心跳的
 * 情况下确认和不确认看起来是一样的。
 *
 * 时长必须远小于心跳超时（1秒），否则节点会掉线，测到的就不是
 * "没有新心跳"而是"电机离线"了。
 */
static void PumpSilent(uint32_t ms)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* ------------------------------------------------------------------
 * 用例1：方向为-1时，反馈换算和目标换算必须互为逆运算
 * ------------------------------------------------------------------ */

static void TestDirectionConversion(void)
{
    MotorManager_Status status;

    TestPrint("\r\n== SIM 1: DIRECTION -1 APPLIES TO BOTH FEEDBACK AND TARGET ==\r\n");

    /* 先建立零点：电机轴停在1.0转处 */
    Pump(60U, STW_STATE_IDLE, 1.0f);
    Report("S1.1 SetZero accepted",
           MotorManager_SetZero(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    /* 电机轴再走0.25转 → 输出轴本应+11.25°，方向为-1后是-11.25° */
    Pump(60U, STW_STATE_IDLE, 1.25f);

    Report("S1.2 GetStatus",
           MotorManager_GetStatus(TEST_NODE_ID, &status), MOTOR_MGR_ACCEPTED);

    /* 原始反馈字段必须保留驱动器原始含义，不能被方向改符号 */
    ReportFloat("S1.3 pos_raw keeps driver sign",
                status.position_rev, 1.25f);

    /* 输出轴角度 = 方向 × (反馈 − 零点) × 360 ÷ 减速比
     *            = -1 × (1.25 − 1.0) × 360 ÷ 8 = -11.25°
     */
    ReportFloat("S1.4 output angle with dir -1",
                status.angle_deg, -11.25f);

    /* 位置启动到闭环，然后下发输出轴+10°，看换算到电机轴是多少 */
    ClearEvents();
    SimCan_ClearLog();

    Report("S1.5 StartPosition",
           MotorManager_StartPosition(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    (void)PumpUntil(&saw_position_ready, 1.25f);
    Report("S1.6 reached closed loop", saw_position_ready, 1);

    SimCan_ClearLog();

    Report("S1.7 SetPosition +10",
           MotorManager_SetPosition(TEST_NODE_ID, 10.0f),
           MOTOR_MGR_ACCEPTED_SENT);

    /* 电机轴目标 = 零点 + 方向 × 输出轴角度 × 减速比 ÷ 360
     *            = 1.0 + (-1) × 10 × 8 ÷ 360 = 0.77778转
     * 若方向只反转发送指令、不参与反馈换算，S1.4会变成+11.25，
     * 这里会变成1.22222，两个用例一起才能锁住"同方向"这件事。
     */
    Report("S1.8 position frame sent",
           SimCan_SentValue(STW_CMD_SET_POSITION, TEST_NODE_ID, 0.77778f), 1);
}

/* ------------------------------------------------------------------
 * 用例2：速度超过配置上限 → 拒绝，且一帧速度都没发出去
 * ------------------------------------------------------------------ */

static void TestSpeedLimit(void)
{
    MotorManager_Result result;

    TestPrint("\r\n== SIM 2: SPEED OVER CONFIG LIMIT IS REJECTED, NOT CLAMPED ==\r\n");

    /* 先退出位置模式：上一个用例结束时电机停在位置保持上，
     * 不先停下来，S2.1会被POSITION_MODE挡下，测的就不是速度上限了。
     */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    /* 上限是3转/秒。先确认边界值本身是放行的：判定是"大于上限才拒绝"，
     * 若写成"大于等于"，默认配置下串口的S命令（正好3转/秒）会起不来。
     */
    SimCan_ClearLog();

    result = MotorManager_StartVelocity(TEST_NODE_ID, -3.0f);
    Report("S2.1 exactly at limit accepted", result, MOTOR_MGR_ACCEPTED);

    /* 取消掉这次登记，回到可以重新启动的状态 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    SimCan_ClearLog();

    result = MotorManager_StartVelocity(TEST_NODE_ID, 3.5f);
    Report("S2.2 over limit rejected", result,
           MOTOR_MGR_REJECTED_SPEED_LIMIT);

    /* 拒绝必须发生在发送之前：一帧都不能出去，更不能截断成3.0下发 */
    Report("S2.3 no frame sent at all", (long)SimCan_TxAcceptedCount(), 0);
    Report("S2.4 no velocity frame", SimCan_SentCommand(STW_CMD_SET_VELOCITY), 0);
    Report("S2.5 not clamped to limit",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, 3.0f), 0);

    /* 负方向同样按绝对值判上限 */
    result = MotorManager_StartVelocity(TEST_NODE_ID, -3.5f);
    Report("S2.6 negative over limit rejected", result,
           MOTOR_MGR_REJECTED_SPEED_LIMIT);

    /* 拒绝之后没有留下任何启动任务，不能把节点卡在BUSY上 */
    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S2.7 no start left pending", status.start_pending, 0);
}

/* ------------------------------------------------------------------
 * 用例3：发送队列持续满、心跳一直正常 → 总超时后取消
 *
 * 这是本次要修的那个问题：单步重试每20ms都等得到下一次机会，
 * 光靠单步门控永远退不出来，只有独立的总计时能兜底。
 * ------------------------------------------------------------------ */

static void TestStuckQueueTotalTimeout(void)
{
    uint32_t elapsed;
    MotorManager_Status status;

    TestPrint("\r\n== SIM 3: STUCK TX QUEUE + HEALTHY HEARTBEAT -> TOTAL TIMEOUT ==\r\n");

    /* 先把"已下发记录"弄成一个已知值：正常启动一次（方向-1，请求-1.0，
     * 驱动器收到+1.0），再停下来。停止不清零这个记录，所以下面那次卡住的
     * 启动应该原样保留它，而不是被还没发出去的新目标覆盖。
     */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    (void)MotorManager_StartVelocity(TEST_NODE_ID, -1.0f);
    (void)PumpUntil(&saw_speed_ready, 1.25f);

    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S3.0a joint record before",
                status.command_joint_rev_s, -1.0f);
    ReportFloat("S3.0b driver record before",
                status.command_driver_rev_s, 1.0f);

    ClearEvents();
    SimCan_ClearLog();

    /* 从这里开始每一次发送都报队列满，而心跳一直正常。
     * 排空状态不跟着发送结果走：队列满和队列空是两回事，
     * 但本用例测的是启动流程，不碰停止流程，drained保持默认的"空"。
     */
    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_BUSY);

    /* 计时起点必须打在调用启动接口之前：管理器是在"接受请求"那一刻开始
     * 计时的，晚一点记录就少算这段时间（光是一次打印就占了十几毫秒），
     * 管理器在3000ms准时超时，这里却只量到两千九百多，会误判成提前超时。
     * 中途也不要重新计时，否则测的就是"上一次重试之后过了多久"。
     */
    uint32_t begin = HAL_GetTick();
    MotorManager_Result result =
        MotorManager_StartVelocity(TEST_NODE_ID, 1.0f);

    Report("S3.1 StartVelocity accepted", result, MOTOR_MGR_ACCEPTED);

    while (!saw_speed_timeout_total)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= WAIT_BOUND_MS) break;

        /* 心跳保持正常：电机一直在，队列就是满的 */
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_IDLE);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    elapsed = (uint32_t)(HAL_GetTick() - begin);

    Report("S3.2 total timeout fired", saw_speed_timeout_total, 1);
    Report("S3.3 no closed-loop timeout", saw_speed_timeout_closed_loop, 0);

    /* 不能早于总超时：提前取消会把一次正常的慢启动误杀 */
    Report("S3.4 not before total timeout",
           (elapsed >= TOTAL_TIMEOUT_MS) ? 1 : 0, 1);

    /* 不能远远晚于总超时：晚了就说明还在无限重试 */
    Report("S3.5 not long after total timeout",
           (elapsed <= TOTAL_TIMEOUT_MAX) ? 1 : 0, 1);

    char note[64];
    snprintf(note, sizeof(note), "elapsed=%lu ms",
             (unsigned long)elapsed);
    ReportNote("S3 elapsed", note);

    /* 一帧都没发出去过：队列一直是满的 */
    Report("S3.6 nothing was sent", (long)SimCan_TxAcceptedCount(), 0);

    /* 连接被接受了，但目标速度一帧都没上总线——"已下发记录"必须还是S3.0
     * 那个值。若在"接受请求"那一刻就写记录，这里会变成+1.0/-1.0，
     * 也就是报出一个从来没发出去过的速度。
     */
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S3.7 unsent target not recorded",
                status.command_joint_rev_s, -1.0f);
    ReportFloat("S3.8 unsent driver not recorded",
                status.command_driver_rev_s, 1.0f);

    /* 恢复可发送，并确认总超时之后没有残留的启动任务 */
    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_OK);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S3.9 start cancelled", status.start_pending, 0);
}

/* ------------------------------------------------------------------
 * 用例4：启动途中请求停止 → 那条启动流程不会再恢复
 * ------------------------------------------------------------------ */

static void TestCancelDuringStart(void)
{
    TestPrint("\r\n== SIM 4: STOP DURING START MUST NOT RESUME THAT START ==\r\n");

    /* 回到干净的IDLE：上一次用例结束时留下过停止任务 */
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    SimCan_ClearLog();

    Report("S4.1 StartVelocity accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    /* 只推进一点点，让启动流程刚登记、还没走完 */
    Pump(60U, STW_STATE_IDLE, 1.25f);

    Report("S4.2 stop accepted",
           MotorManager_RequestStop(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    /* 从这里开始记录：停止之后还发出去的每一帧都算"启动被恢复了" */
    SimCan_ClearLog();

    /* 心跳一直正常、位置反馈一直是"已停稳"——也就是说，
     * 如果启动步骤没被取消，它完全有条件接着跑完并把电机开起来。
     */
    Pump(3000U, STW_STATE_IDLE, 1.25f);

    Report("S4.3 no speed frame after stop",
           SimCan_SentCommand(STW_CMD_SET_VELOCITY), 0);
    Report("S4.4 no closed loop after stop",
           SimCan_SentAxisState(TEST_NODE_ID, STW_STATE_CLOSED_LOOP), 0);
    Report("S4.5 start never became ready", saw_speed_ready, 0);

    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S4.6 start pending cleared", status.start_pending, 0);

    /* 停止流程本身必须仍然完成了：取消启动不等于把停止也丢掉 */
    Report("S4.7 stop reached IDLE", status.run_requested, 0);
}

/* ------------------------------------------------------------------
 * 用例5：总超时之后，位置启动同样能被取消（位置链路一起验证）
 * ------------------------------------------------------------------ */

static void TestPositionStuckQueue(void)
{
    TestPrint("\r\n== SIM 5: POSITION START ALSO BOUNDED BY TOTAL TIMEOUT ==\r\n");

    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    SimCan_ClearLog();

    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_BUSY);

    /* 与S3同理：起点打在调用之前，中途不重新计时 */
    uint32_t begin = HAL_GetTick();
    MotorManager_Result result =
        MotorManager_StartPosition(TEST_NODE_ID);

    Report("S5.1 StartPosition accepted", result, MOTOR_MGR_ACCEPTED);

    while (!saw_position_timeout_total)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= WAIT_BOUND_MS) break;

        InjectHeartbeat(TEST_NODE_ID, STW_STATE_IDLE);
        InjectEncoder(TEST_NODE_ID, 1.25f, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    uint32_t elapsed = (uint32_t)(HAL_GetTick() - begin);

    Report("S5.2 total timeout fired", saw_position_timeout_total, 1);
    Report("S5.3 no closed-loop timeout", saw_position_timeout_closed_loop, 0);
    Report("S5.4 not before total timeout",
           (elapsed >= TOTAL_TIMEOUT_MS) ? 1 : 0, 1);
    Report("S5.5 not long after total timeout",
           (elapsed <= TOTAL_TIMEOUT_MAX) ? 1 : 0, 1);

    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_OK);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S5.6 start cancelled", status.start_pending, 0);
}

/* ------------------------------------------------------------------
 * 用例6：方向-1时，速度的下发值和事件提示必须是同一个"关节方向"
 *
 * 串口上最容易看错的就是这一处：操作者请求关节正转，驱动器收到负值
 * （对，方向确实生效了），但事件若照搬驱动器那个数，应用就会提示
 * "反转"（错）——把一次正确的下发报告成了相反的动作。
 * ------------------------------------------------------------------ */

static void TestSpeedDirectionAndEvent(void)
{
    TestPrint("\r\n== SIM 6: DIRECTION -1 KEEPS JOINT SIGN IN SPEED AND EVENT ==\r\n");

    /* 从头开始：确认停在干净的IDLE上，没有残留的启动/停止任务 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    SimCan_ClearLog();

    /* 关节正方向+2转/秒。方向为-1，驱动器应当收到-2 */
    MotorManager_Result result =
        MotorManager_StartVelocity(TEST_NODE_ID, 2.0f);

    Report("S6.1 StartVelocity accepted", result, MOTOR_MGR_ACCEPTED);

    (void)PumpUntil(&saw_speed_ready, 1.25f);
    Report("S6.2 reached speed ready", saw_speed_ready, 1);

    Report("S6.3 driver got reversed sign",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, -2.0f), 1);

    /* 同一个请求不能又按原符号发一遍：两个符号都发出去过，
     * 就说明方向换算没起作用。启动流程中途那条0速度帧不会被这条命中，
     * 它离±2足够远。
     */
    Report("S6.4 driver never got the raw sign",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, 2.0f), 0);

    /* 事件里的joint值才是应用层用来提示正反转的那个数 */
    ReportFloat("S6.5 event joint velocity", ready_joint_rev_s, 2.0f);
    ReportFloat("S6.6 event driver velocity", ready_driver_rev_s, -2.0f);

    /* 这里两个数都是电机轴转/秒，且都按关节正方向定符号——不是输出轴转速。
     * 减速比8：请求2转/秒对应输出轴0.25转/秒。换算到输出轴要再除以减速比，
     * 别把这里当成已经除过的结果。
     *
     * 运行中反向调速：关节-1.5，驱动器应当收到+1.5。
     * 只测启动路径的话，更新路径的方向换算可以整个写反而不被发现——
     * 那是操作者平时最常用的那条路。
     */
    Pump(20U, STW_STATE_CLOSED_LOOP, 1.25f);
    SimCan_ClearLog();

    MotorManager_Status status;
    Report("S6.7 running update accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, -1.5f),
           MOTOR_MGR_ACCEPTED_UPDATED);

    Report("S6.8 update reversed sign",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, 1.5f), 1);
    Report("S6.9 update not raw sign",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, -1.5f), 0);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S6.10 recorded joint velocity",
                status.command_joint_rev_s, -1.5f);
    ReportFloat("S6.11 recorded driver velocity",
                status.command_driver_rev_s, 1.5f);

    /* 调速发不出去时，记录必须还是上一次成功的那个数。
     * "记录已下发值"和"记录用户想要的值"是两回事：写成后者的话，
     * 操作者会看到一个根本没发出去的转速，而驱动器还在按旧值转。
     */
    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_BUSY);
    SimCan_ClearLog();

    Report("S6.12 update rejected when busy",
           MotorManager_StartVelocity(TEST_NODE_ID, -2.5f),
           MOTOR_MGR_REJECTED_TX_BUSY);

    Report("S6.13 nothing accepted while busy",
           (long)SimCan_TxAcceptedCount(), 0);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S6.14 failed update kept joint",
                status.command_joint_rev_s, -1.5f);
    ReportFloat("S6.15 failed update kept driver",
                status.command_driver_rev_s, 1.5f);

    SimCan_SetSendResult(TEST_BUS_INDEX, HAL_OK);

    /* 收尾：让后面重新加用例时不必先猜这里留下了什么状态 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);
}

/* ------------------------------------------------------------------
 * 用例7：停止流程里"入队"和"排空"是两道门，缺一不可
 *
 * 真实的发送队列有若干个槽位，"发成功"只说明帧进了队列：它可能还没轮到
 * 发送，也可能因为总线异常一直排队。所以停止流程必须分成两步看——
 * 先等自己排在前面那些闭环命令出队，再去看更新过的心跳。
 *
 * 这段顺序在真机上几乎撞不到（队列通常瞬间就空了），但它是停止流程里
 * 唯一真正在等的部分，写反了就会在通信异常时把"命令还在队列里"当成
 * "电机已经停了"。
 * ------------------------------------------------------------------ */

static void TestStopDrainOrdering(void)
{
    MotorManager_Status status;

    TestPrint("\r\n== SIM 7: STOP NEEDS DRAIN, THEN A NEWER IDLE HEARTBEAT ==\r\n");

    /* 先让节点真的转起来：没有运行中的电机，停止流程就没有要等的东西。
     * 起点标记必须在这里清一次——上一个用例留下的saw_speed_ready会让
     * 下面的等待立刻返回，节点其实根本没起来。
     */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    Report("S7.0 speed start accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    (void)PumpUntil(&saw_speed_ready, 1.25f);
    Report("S7.1 node is running", saw_speed_ready, 1);

    /* 构造"IDLE已经入队、但队列里还有东西"：
     * 发送仍然返回成功（帧确实进了队列），只是队列排不空。
     */
    SimCan_SetTxQueueDrained(TEST_BUS_INDEX, 0U);

    ClearEvents();
    SimCan_ClearLog();

    Report("S7.2 stop accepted",
           MotorManager_RequestStop(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    /* 这400ms里心跳一直按IDLE报——也就是把"队列没排空"之外的理由全排除掉：
     * 心跳是新的、状态是IDLE、节点在线，只差队列没空这一件事。
     * 这样若实现漏掉排空判断，就会立刻确认，用例才抓得住它。
     * （真机上这时驱动器多半还在闭环里，因为IDLE命令还没轮到发送；
     *   故意报IDLE是为了让用例更严，不是模拟更真。）
     *
     * 时长必须短于停止总超时（2秒），否则测到的是超时而不是排空等待。
     */
    Pump(400U, STW_STATE_IDLE, 1.25f);

    Report("S7.3 IDLE frame was enqueued", saw_idle_enqueued, 1);
    /* 队列没排空，心跳再新也不能算停止成功 */
    Report("S7.4 not confirmed while undrained", saw_idle_confirmed, 0);
    Report("S7.5 not yet timed out", saw_stop_unconfirmed, 0);

    /* 队列排空了，但没有新心跳：还是不能确认。
     * 确认要比的是"命令发出之后"的心跳，队列排空本身不是执行证据——
     * 帧出去了，对方有没有照做，只有心跳能说。
     */
    SimCan_SetTxQueueDrained(TEST_BUS_INDEX, 1U);
    PumpSilent(120U);

    Report("S7.6 drain alone is not enough", saw_idle_confirmed, 0);
    Report("S7.7 still not timed out", saw_stop_unconfirmed, 0);

    /* 补上一条更新的IDLE心跳，这时才允许确认 */
    Pump(60U, STW_STATE_IDLE, 1.25f);

    Report("S7.8 confirmed on newer heartbeat", saw_idle_confirmed, 1);
    Report("S7.9 stop did not fail", saw_stop_unconfirmed, 0);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S7.10 run released", status.run_requested, 0);
    Report("S7.11 no stop left pending", status.stop_pending, 0);
    Report("S7.12 stop not marked failed", status.stop_failed, 0);
}

/* ------------------------------------------------------------------
 * 用例8：队列始终排不空 → 停止总超时后如实报告"未确认"
 *
 * 这条是S7的反面：不能因为等不到就自己宣布停机成功。
 * 电机可能真的停了，也可能还转着，软件没有证据就不能说它停了。
 *
 * 超时之后还有两件事要验，都在本用例后半段：
 *   1. 四个启动/下发入口继续被挡住。一次通信抖动不该让电机被重新开起来。
 *      挡住它们的是stop_step停在FAILED上，与run_requested无关——
 *      所以这里逐个调入口验行为，不去断言run_requested这个中间量。
 *   2. 队列恢复后重试停止必须能成功。挡死是安全，卡死是故障。
 * ------------------------------------------------------------------ */

static void TestStopDrainNeverCompletes(void)
{
    uint32_t elapsed;

    TestPrint("\r\n== SIM 8: STOP STUCK UNDRAINED -> UNCONFIRMED, NOT SUCCESS ==\r\n");

    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    Report("S8.0 speed start accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    (void)PumpUntil(&saw_speed_ready, 1.25f);
    Report("S8.1 node is running", saw_speed_ready, 1);

    SimCan_SetTxQueueDrained(TEST_BUS_INDEX, 0U);

    ClearEvents();
    SimCan_ClearLog();

    /* 与S3/S5同理：起点打在调用之前，中途不重新计时 */
    uint32_t begin = HAL_GetTick();
    Report("S8.2 stop accepted",
           MotorManager_RequestStop(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    while (!saw_stop_unconfirmed)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= WAIT_BOUND_MS) break;

        /* 心跳一直正常：不是电机失联，纯粹是队列排不空 */
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_IDLE);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    elapsed = (uint32_t)(HAL_GetTick() - begin);

    Report("S8.3 reported unconfirmed", saw_stop_unconfirmed, 1);
    Report("S8.4 never claimed confirmed", saw_idle_confirmed, 0);

    /* 不能提前认输：队列慢不等于停不下来 */
    Report("S8.5 not before stop timeout",
           (elapsed >= STOP_TIMEOUT_MS) ? 1 : 0, 1);
    /* 也不能无限等下去 */
    Report("S8.6 not long after stop timeout",
           (elapsed <= STOP_TIMEOUT_MAX) ? 1 : 0, 1);

    char note[64];
    snprintf(note, sizeof(note), "elapsed=%lu ms", (unsigned long)elapsed);
    ReportNote("S8 elapsed", note);

    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);

    /* 超时只是"没确认"，不是"已经停了"：stop_step停在FAILED上，
     * 四个入口都必须继续被挡住，否则一次通信抖动就能把电机重新开起来。
     */
    Report("S8.7 stop marked failed", status.stop_failed, 1);
    Report("S8.8 stop not pending anymore", status.stop_pending, 0);

    Report("S8.9 restart blocked",
           MotorManager_StartVelocity(TEST_NODE_ID, 1.0f),
           MOTOR_MGR_REJECTED_STOP_PENDING);
    Report("S8.10 position start blocked",
           MotorManager_StartPosition(TEST_NODE_ID),
           MOTOR_MGR_REJECTED_STOP_PENDING);
    Report("S8.11 set position blocked",
           MotorManager_SetPosition(TEST_NODE_ID, 5.0f),
           MOTOR_MGR_REJECTED_STOP_PENDING);
    Report("S8.12 set zero blocked",
           MotorManager_SetZero(TEST_NODE_ID),
           MOTOR_MGR_REJECTED_STOP_PENDING);

    /* 上面四条能成立靠的是stop_step这个互锁，不是run_requested。
     * 本用例里run_requested已经被MonitorRunning清成0了：心跳一直按IDLE报，
     * 那条监控认为"软件以为在跑、驱动器实际没在跑"的脱节已经解除，就如实清掉。
     * 这是有意的，也不影响拦截——真机上驱动器多半还在报CLOSED_LOOP
     * （我们的IDLE命令卡在队列里没出去），那时run_requested会保持1。
     * 两种情况下"能重新启动"都走不通，所以这里不去断言run_requested的具体值。
     */
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S8.13 no start left pending", status.start_pending, 0);

    /* 允许重试：队列恢复之后再来一次，这一次必须能确认，
     * 否则一次通信抖动就会把节点永久卡在"停不下来"上。
     */
    SimCan_SetTxQueueDrained(TEST_BUS_INDEX, 1U);
    ClearEvents();

    Report("S8.14 retry accepted",
           MotorManager_RequestStop(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    Pump(400U, STW_STATE_IDLE, 1.25f);

    Report("S8.15 retry confirmed", saw_idle_confirmed, 1);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S8.16 run released after retry", status.run_requested, 0);
    Report("S8.17 no stop left pending", status.stop_pending, 0);
}

/* ------------------------------------------------------------------
 * 用例9：启动流程里那帧零速度不算"目标"，不写进已下发记录
 *
 * 启动序列先给一帧零速度，是为了不让驱动器重新闭环时沿用里面的旧速度，
 * 属于流程自己的保护动作。它若被当成目标记下来，就会出现这种结果：
 * 操作者请求2转/秒、命令还在队列里没发出去，GetStatus却报0，
 * 同时还把上一条历史值抹掉了——排查问题时正好丢掉最有用的一条线索。
 * ------------------------------------------------------------------ */

static void TestStartupZeroNotRecorded(void)
{
    MotorManager_Status status;

    TestPrint("\r\n== SIM 9: STARTUP ZERO FRAME IS NOT A RECORDED TARGET ==\r\n");

    /* 先把记录置成已知值：正常启动一次（关节-1.0 → 驱动器+1.0）再停下 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    ClearEvents();
    (void)MotorManager_StartVelocity(TEST_NODE_ID, -1.0f);
    (void)PumpUntil(&saw_speed_ready, 1.25f);

    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S9.1 joint record before",
                status.command_joint_rev_s, -1.0f);
    ReportFloat("S9.2 driver record before",
                status.command_driver_rev_s, 1.0f);

    /* 新的一次启动，请求反方向+2.0。发送一切正常，所以启动序列会一路
     * 走到零速度那一帧；心跳保持IDLE，流程就停在等闭环确认上，
     * 不会去发目标速度——正好把"零速度已发出、目标还没发"这一刻留住。
     */
    ClearEvents();
    SimCan_ClearLog();

    Report("S9.3 start accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    /* 200ms够走完 CLEAR_ERRORS/IDLE/MODE/ZERO/CLOSED_LOOP 这五步
     * （每步间隔20ms），又远小于总超时3秒和心跳超时1秒。
     */
    Pump(200U, STW_STATE_IDLE, 1.25f);

    /* 零速度那帧确实发出去了，这是本用例的前提 */
    Report("S9.4 zero frame was sent",
           SimCan_SentValue(STW_CMD_SET_VELOCITY, TEST_NODE_ID, 0.0f), 1);

    /* 但它不改变记录：既没被记成0，也没被还没发出去的+2.0顶掉 */
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S9.5 zero frame not recorded",
                status.command_joint_rev_s, -1.0f);
    ReportFloat("S9.6 zero driver not recorded",
                status.command_driver_rev_s, 1.0f);

    Report("S9.7 start still pending", status.start_pending, 1);

    /* 收尾：把这条没走完的启动取消掉 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.25f);
}

/* ------------------------------------------------------------------ */

HAL_StatusTypeDef MotorManagerSimTest_Init(FDCAN_HandleTypeDef *can1,
                                           FDCAN_HandleTypeDef *can2,
                                           UART_HandleTypeDef *uart)
{
    if (can1 == NULL || can2 == NULL || uart == NULL) return HAL_ERROR;

    if (BSP_UART_Start(uart) != HAL_OK) return HAL_ERROR;

    TestPrint("\r\n=== MOTOR MANAGER SIMULATED BUS TEST ===\r\n");
    TestPrint("FAKE BSP_CAN: NO FRAME REACHES ANY MOTOR\r\n");

    SimCan_Reset();
    SimCan_RegisterBus(can1, 0U);
    SimCan_RegisterBus(can2, 1U);

    if (MotorManager_InitWithConfig(sim_config, 1U, can1, can2) != HAL_OK)
    {
        TestPrint("SIM INIT FAILED\r\n");
        return HAL_ERROR;
    }

    MotorManager_SetEventCallback(OnEvent, NULL);

    Report("S0.1 IsReady", MotorManager_IsReady(), 1);
    Report("S0.2 GetNodeCount", MotorManager_GetNodeCount(), 1);
    Report("S0.3 node id", MotorManager_GetNodeId(0U), TEST_NODE_ID);

    TestDirectionConversion();
    TestSpeedLimit();
    TestStuckQueueTotalTimeout();
    TestCancelDuringStart();
    TestPositionStuckQueue();
    TestSpeedDirectionAndEvent();
    TestStopDrainOrdering();
    TestStopDrainNeverCompletes();
    TestStartupZeroNotRecorded();

    char summary[96];
    snprintf(summary, sizeof(summary),
             "\r\nSIMTEST: %u PASS, %u FAIL (log overflow=%lu)\r\n",
             (unsigned int)test_pass, (unsigned int)test_fail,
             (unsigned long)SimCan_LogOverflow());
    TestPrint(summary);

    TestPrint(test_fail == 0U
              ? "RESULT: ALL CHECKS PASSED\r\n"
              : "RESULT: FAILURES PRESENT - SEE FAIL LINES ABOVE\r\n");

    return HAL_OK;
}

void MotorManagerSimTest_Process(void)
{
    /* 全部用例在Init里同步跑完。主循环不再推进任何状态机：
     * 这些用例会故意让发送一直失败，让它继续跑只会污染下一条用例的前提。
     */
}
