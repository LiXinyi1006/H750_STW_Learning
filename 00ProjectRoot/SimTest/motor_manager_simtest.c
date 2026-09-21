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
 *  10. 速度模式越限：角度越过配置限位、且命令还在往外推时，
 *      自动走完整停止流程；限位内不得误触发，尤其是紧贴限位内侧那一段
 *  11. 主机链路失联：超过设定时间没有主机命令，自动走完整停止流程；
 *      启动过程本身不能被自己的看门狗掐断
 *  12. 位置模式的到位跟踪：停稳且在容差内才算到位（高速穿过目标不算）、
 *      到位后被推走要报、回到容差内要再报一次、超时只报一次且不中止跟踪、
 *      停止流程一登记跟踪立即作废
 *  13. 节点健康：上电没收到心跳前不报任何事；空闲时掉线也要报且只报一次，
 *      掉线作废零点、回来之前速度起不来；驱动错误码只报变化；反馈丢失
 *      空闲时只上报、速度模式下真的停机
 *  14. GROUP分批发送：八台跨两条总线，受理时一帧不发；队列满时不放弃、
 *      下一拍接着发，队列一恢复就把剩下的全部补上；队列一直满则按总超时
 *      收场且不冒充成功；一组还在发时第二组被挡；发送途中登记停止会中止
 *      整组，但已经入队的那几台不追回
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
 *
 * 角度限位刻意和motor_config.c的默认表保持一致：限位同时是位置目标边界
 * 和速度模式越限阈值，用例里写死一个跟现场不同的数，会让人分不清哪个才算数。
 * 现场从±30°放宽到±45°时这里一并跟着改（S10的推入角度就是这么定出来的）。
 */
static const MotorConfig sim_config[1] = {
    {
        .node_id            = TEST_NODE_ID,
        .bus_index          = TEST_BUS_INDEX,
        .gear_ratio         = 8.0f,
        .direction          = -1.0f,
        .min_angle_deg      = -45.0f,
        .max_angle_deg      = 45.0f,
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
static void InjectHeartbeatWithError(uint8_t node_id, uint8_t axis_state,
                                     uint32_t axis_error)
{
    uint8_t data[8] = {0};
    memcpy(data, &axis_error, sizeof(axis_error));
    data[4] = axis_state;

    if (SimCan_PushRx(TEST_BUS_INDEX,
                      ((uint32_t)node_id << 5U) | STW_CMD_HEARTBEAT,
                      data, 8U) == 0U)
    {
        ReportNote("RX QUEUE FULL", "heartbeat dropped");
    }
}

static void InjectHeartbeat(uint8_t node_id, uint8_t axis_state)
{
    InjectHeartbeatWithError(node_id, axis_state, 0U);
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

/* 两道运行期保护。分开记是有意的：它们都会紧接着触发一次停止，
 * 只看"有没有停下来"分不出是哪一道动作的。
 */
static uint8_t saw_limit_tripped;
static uint8_t saw_host_lost;

/* 节点健康的四个事件。上下线要计数而不是只置标记：
 * 这一组最容易出的错是"每轮刷一条"，只记"有没有"照样全绿。
 */
static uint8_t  saw_node_offline;
static uint8_t  saw_node_online;
static uint8_t  saw_axis_error;
static uint8_t  saw_feedback_lost;
static uint16_t online_count;
static uint16_t offline_count;
static uint16_t axis_error_count;
static uint16_t feedback_lost_count;
static uint32_t last_axis_error;
/* 事件里带出来的零点是否有效，用来钉"掉线后回来必须先按Z"这条提示 */
static uint8_t  node_online_zero_valid;

/* 保护事件带出来的角度，用于确认报的是触发那一刻的实际位置，
 * 而不是只发了个事件、数值没填。
 */
static float tripped_angle_deg;

/* 到位跟踪的三个事件。分开记：它们都发生在同一次目标的生命周期里，
 * 合成一个"有动静了"就分不出到底报的是哪一条。
 * REACHED可能报不止一次（到位→被推走→再到位），所以另外记次数。
 */
static uint8_t saw_reached;
static uint8_t saw_not_reached;
static uint8_t saw_departed;
static uint8_t reached_count;

/* 到位事件带出来的实际角度和目标角度。两个都要：只有实际角度的话，
 * 分不清"到了但目标记错了"和"目标对但角度算错了"。
 */
static float arrival_angle_deg;
static float arrival_target_deg;

/* SPEED_READY带的两个速度值：一个应当是操作者请求的关节方向，
 * 一个应当是驱动器实际收到的值。方向为-1时两者符号相反。
 */
static float ready_joint_rev_s;
static float ready_driver_rev_s;

/* GROUP发送的两个收场事件。同样要计数：整组只该收场一次，
 * 记"有没有"的话，一个每轮都报一条的实现在这里照样全绿。
 */
static uint8_t  saw_group_sent;
static uint8_t  saw_group_incomplete;
static uint16_t group_sent_count;
static uint16_t group_incomplete_count;
static uint8_t  last_group_sent;
static uint8_t  last_group_total;
static uint8_t  last_group_reject;
static uint8_t  last_group_node;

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

        case MOTOR_MGR_EVENT_SPEED_LIMIT_TRIPPED:
            saw_limit_tripped = 1U;
            tripped_angle_deg = info->angle_deg;
            break;

        case MOTOR_MGR_EVENT_HOST_LOST:
            saw_host_lost = 1U;
            tripped_angle_deg = info->angle_deg;
            break;

        case MOTOR_MGR_EVENT_POSITION_REACHED:
            saw_reached = 1U;
            reached_count++;
            arrival_angle_deg = info->angle_deg;
            arrival_target_deg = info->target_angle_deg;
            break;

        case MOTOR_MGR_EVENT_POSITION_NOT_REACHED:
            saw_not_reached = 1U;
            arrival_angle_deg = info->angle_deg;
            arrival_target_deg = info->target_angle_deg;
            break;

        case MOTOR_MGR_EVENT_POSITION_DEPARTED:
            saw_departed = 1U;
            arrival_angle_deg = info->angle_deg;
            arrival_target_deg = info->target_angle_deg;
            break;

        case MOTOR_MGR_EVENT_NODE_OFFLINE:
            saw_node_offline = 1U;
            offline_count++;
            break;

        case MOTOR_MGR_EVENT_NODE_ONLINE:
            saw_node_online = 1U;
            online_count++;
            node_online_zero_valid = info->zero_valid;
            break;

        case MOTOR_MGR_EVENT_AXIS_ERROR:
            saw_axis_error = 1U;
            axis_error_count++;
            last_axis_error = info->axis_error;
            break;

        case MOTOR_MGR_EVENT_FEEDBACK_LOST:
            saw_feedback_lost = 1U;
            feedback_lost_count++;
            tripped_angle_deg = info->angle_deg;
            break;

        case MOTOR_MGR_EVENT_GROUP_SENT:
            saw_group_sent = 1U;
            group_sent_count++;
            last_group_sent = info->group_sent;
            last_group_total = info->group_total;
            break;

        case MOTOR_MGR_EVENT_GROUP_INCOMPLETE:
            saw_group_incomplete = 1U;
            group_incomplete_count++;
            last_group_sent = info->group_sent;
            last_group_total = info->group_total;
            last_group_reject = info->reject_reason;
            last_group_node = info->node_id;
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
    saw_limit_tripped = 0U;
    saw_host_lost = 0U;
    saw_node_offline = 0U;
    saw_node_online = 0U;
    saw_axis_error = 0U;
    saw_feedback_lost = 0U;
    online_count = 0U;
    offline_count = 0U;
    axis_error_count = 0U;
    feedback_lost_count = 0U;
    last_axis_error = 0U;
    node_online_zero_valid = 0U;
    saw_reached = 0U;
    saw_not_reached = 0U;
    saw_departed = 0U;
    reached_count = 0U;
    ready_joint_rev_s = 0.0f;
    ready_driver_rev_s = 0.0f;
    tripped_angle_deg = 0.0f;
    saw_group_sent = 0U;
    saw_group_incomplete = 0U;
    group_sent_count = 0U;
    group_incomplete_count = 0U;
    last_group_sent = 0U;
    last_group_total = 0U;
    last_group_reject = 0U;
    last_group_node = 0U;
    arrival_angle_deg = 0.0f;
    arrival_target_deg = 0.0f;
}

/* ------------------------------------------------------------------
 * 推进
 * ------------------------------------------------------------------ */

/* 推进管理模块，期间持续注入心跳和位置反馈。
 * 反馈是必须的：没有新反馈，位置目标会被NO_FEEDBACK挡住，
 * 用例就测不到换算那一步。
 */
static void PumpWithVelocity(uint32_t ms, uint8_t axis_state,
                             float position_rev, float velocity_rev_s)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        InjectHeartbeat(TEST_NODE_ID, axis_state);
        InjectEncoder(TEST_NODE_ID, position_rev, velocity_rev_s);
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* 停稳状态的推进：速度恒为0，也就是"电机停着"。
 * 要注入非零速度的场景（穿目标而过）用上面那个。
 */
static void Pump(uint32_t ms, uint8_t axis_state, float position_rev)
{
    PumpWithVelocity(ms, axis_state, position_rev, 0.0f);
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

/* 只喂心跳、不喂位置反馈。
 *
 * 用来把"心跳还在、位置帧断了"和"整个节点掉线"分开——这两种情况
 * 在上层是两条不同的路径（前者让越限保护失明，后者让零点作废），
 * 只靠PumpSilent只能同时制造出两种，分不出是哪一条在起作用。
 *
 * 时长要卡在反馈超时(500ms)和心跳超时(1000ms)之间：短了反馈还没过期，
 * 长了节点整个掉线，测到的就不是这一条了。
 */
static void PumpHeartbeatOnly(uint32_t ms, uint8_t axis_state)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        InjectHeartbeat(TEST_NODE_ID, axis_state);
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

        /* 心跳保持正常：电机一直在，队列就是满的。
         * 反馈必须跟着一起喂：只喂心跳的话，超过500ms反馈就陈旧了，
         * 速度模式下的"反馈丢失"保护会先一步把电机停掉，启动流程被中止，
         * 这里的总超时就永远不会触发——测到的会变成"反馈丢了"，
         * 而不是本用例要孤立的那一个原因"队列排不空"。
         * S5的同型循环一直是心跳和反馈都喂的。
         */
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_IDLE);
        InjectEncoder(TEST_NODE_ID, 1.25f, 0.0f);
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

/* ------------------------------------------------------------------
 * 用例10：速度模式越限 → 自动走完整停止流程
 *
 * 速度命令本身没有任何内在边界，驱动器会一直按最后一条转下去。
 * 这里要验的是：角度越过配置限位、而且命令还在把它往外推的时候，
 * 软件必须自己把它停下来，而不是只发个事件就等着人来处理——
 * 人在这种场景下恰恰是最不可靠的一环。
 *
 * 被测配置：限位±45°、减速比8、方向-1，所以
 *     角度 = -(反馈转数 - 零点转数) × 45 = (1.0 - 反馈转数) × 45   （零点=1.0）
 * 方向为-1意味着"关节正方向的速度"对应"反馈转数减小"，
 * 这一点如果搞反，用例会往限位内跑，永远触发不了。
 *
 * 两个推入点都是二进制精确值，换算链上没有任何一步产生舍入：
 *     反馈 0.0625 → 角度 42.1875°（限位内，差2.81°）
 *     反馈 -0.125 → 角度 50.625° （已越限，差5.63°）
 * ------------------------------------------------------------------ */

static void TestSpeedLimitProtection(void)
{
    TestPrint("\r\n== SIM 10: SPEED MODE OVER ANGLE LIMIT -> AUTO STOP ==\r\n");

    /* 先停下来，再在一个已知位置重设零点：前面几条用例已经把电机轴
     * 挪到别处了，不重设的话算出来的角度不是这里想要的。
     */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.0f);

    Report("S10.1 zero reset",
           MotorManager_SetZero(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    ClearEvents();
    SimCan_ClearLog();

    /* 关节正方向 +2 → 驱动器收 -2 → 反馈转数减小 → 角度增大 */
    Report("S10.2 speed start accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    (void)PumpUntil(&saw_speed_ready, 1.0f);
    Report("S10.3 running", saw_speed_ready, 1);

    /* 角度到这里仍是0，明显在限位内。先跑一段，确认保护不是
     * "只要在速度模式下就报"——那种实现也能让后面几条通过。
     */
    Pump(120U, STW_STATE_CLOSED_LOOP, 1.0f);
    Report("S10.4 silent while inside limit", saw_limit_tripped, 0);
    Report("S10.5 no stop while inside limit", saw_idle_confirmed, 0);

    /* 再逼到限位内侧2.81°处（角度42.19°，限位45°）。
     * 这一步是为了卡住阈值本身：只在角度0检查的话，一个"角度超过20°就报"
     * 的实现照样能通过S10.4，而那是会在正常运动中间突然停机的错。
     */
    Pump(120U, STW_STATE_CLOSED_LOOP, 0.0625f);
    Report("S10.6 silent just inside limit", saw_limit_tripped, 0);

    /* 越过限位：反馈推到 -0.125转，角度50.625°。
     * 触发之后要改按IDLE回心跳：停止确认的条件就是"驱动器自己报IDLE"，
     * 继续喂CLOSED_LOOP的话永远确认不了，测到的会是停止超时。
     */
    uint32_t begin = HAL_GetTick();
    while (saw_limit_tripped == 0U &&
           (uint32_t)(HAL_GetTick() - begin) < WAIT_BOUND_MS)
    {
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_CLOSED_LOOP);
        InjectEncoder(TEST_NODE_ID, -0.125f, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    Report("S10.7 limit tripped", saw_limit_tripped, 1);

    /* 事件里带的角度必须是触发那一刻的实际角度，不是0也不是别的占位值 */
    ReportFloat("S10.8 tripped angle reported", tripped_angle_deg, 50.625f);

    Pump(400U, STW_STATE_IDLE, -0.125f);

    Report("S10.9 stop confirmed", saw_idle_confirmed, 1);

    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S10.10 run released", status.run_requested, 0);
    Report("S10.11 no stop left pending", status.stop_pending, 0);
    Report("S10.12 stop not marked failed", status.stop_failed, 0);
}

/* ------------------------------------------------------------------
 * 用例11：主机链路失联 → 自动走完整停止流程
 *
 * 上位机一旦不说话了（进程崩溃、线掉了、发到一半停了），电机就会按最后
 * 一条速度命令一直转下去。这条用例验的就是"没人喂狗就自己停"。
 *
 * 用200ms而不是产品上建议Jetson用的500ms：这里只想验"超时后会停"，
 * 阈值本身由S11.4/S11.5单独验，没必要让用例多等300ms。
 * 上限压在600ms，必须远小于心跳超时1秒——节点一旦掉线，
 * 走的就是"驱动器失联"那条释放路径，测到的不是看门狗。
 * ------------------------------------------------------------------ */

#define HOST_TEST_TIMEOUT_MS  200U
#define HOST_TEST_TIMEOUT_MAX 600U

static void TestHostLinkWatchdog(void)
{
    TestPrint("\r\n== SIM 11: HOST LINK LOST -> AUTO STOP ==\r\n");

    Report("S11.0 watchdog off by default",
           (long)MotorManager_GetHostTimeout(), 0);

    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.0f);
    (void)MotorManager_SetZero(TEST_NODE_ID);

    MotorManager_SetHostTimeout(HOST_TEST_TIMEOUT_MS);
    MotorManager_NotifyHostAlive();

    ClearEvents();

    Report("S11.1 speed start accepted",
           MotorManager_StartVelocity(TEST_NODE_ID, 2.0f), MOTOR_MGR_ACCEPTED);

    /* 启动期间必须继续喂狗：这一段主机还在（就是发起启动的那一方），
     * 不喂的话看门狗会把一次正常的启动从中间掐断，
     * 测到的就变成"启动被自己的保护打断"而不是"失联后停机"。
     */
    uint32_t begin = HAL_GetTick();
    uint32_t fed_at = begin;

    while (saw_speed_ready == 0U &&
           (uint32_t)(HAL_GetTick() - begin) < WAIT_BOUND_MS)
    {
        MotorManager_NotifyHostAlive();
        fed_at = HAL_GetTick();
        InjectHeartbeat(TEST_NODE_ID,
                        SimCan_SentAxisState(TEST_NODE_ID,
                                             STW_STATE_CLOSED_LOOP) != 0U
                            ? STW_STATE_CLOSED_LOOP : STW_STATE_IDLE);
        InjectEncoder(TEST_NODE_ID, 1.0f, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    Report("S11.2 running", saw_speed_ready, 1);

    ClearEvents();

    /* 从这里起不再喂狗。起点必须贴着最后一次NotifyHostAlive记下来，
     * 不能在这里现取：中间隔着一句Report，而TestPrint里有一句无条件的
     * HAL_Delay(10U)，在这里取会晚上十几毫秒，量出来的elapsed跟着少十几毫秒。
     * 看门狗最早只能在喂狗后201ms被检测到，起点一晚，
     * S11.4（elapsed >= HOST_TEST_TIMEOUT_MS）就会稳定判成"提前超时"。
     */

    begin = HAL_GetTick();
    while (saw_host_lost == 0U &&
           (uint32_t)(HAL_GetTick() - begin) < WAIT_BOUND_MS)
    {
        /* 心跳和反馈照常：节点必须一直在线，否则先触发的是失联释放 */
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_CLOSED_LOOP);
        InjectEncoder(TEST_NODE_ID, 1.0f, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    uint32_t elapsed = (uint32_t)(HAL_GetTick() - fed_at);

    Report("S11.3 host lost reported", saw_host_lost, 1);

    /* 两个方向都要卡：早了说明根本没等够超时，晚了说明看门狗不灵 */
    Report("S11.4 not before the timeout",
           (elapsed >= HOST_TEST_TIMEOUT_MS) ? 1 : 0, 1);
    Report("S11.5 not long after it",
           (elapsed <= HOST_TEST_TIMEOUT_MAX) ? 1 : 0, 1);

    /* 角度一直在限位内，越限保护不该插手：两道保护必须分得开，
     * 否则"看门狗在起作用"这个结论就可能是越限保护凑出来的。
     */
    Report("S11.6 limit did not trip", saw_limit_tripped, 0);

    char note[64];
    snprintf(note, sizeof(note), "elapsed=%lu ms", (unsigned long)elapsed);
    ReportNote("S11 elapsed", note);

    /* 触发之后按IDLE回心跳，让停止流程走完 */
    Pump(400U, STW_STATE_IDLE, 1.0f);

    Report("S11.7 stop confirmed", saw_idle_confirmed, 1);

    MotorManager_Status status;
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S11.8 run released", status.run_requested, 0);
    Report("S11.9 no stop left pending", status.stop_pending, 0);

    /* 收尾：关掉看门狗，避免影响后面再加的用例 */
    MotorManager_SetHostTimeout(0U);
}

/* ------------------------------------------------------------------
 * 用例12：位置模式的到位跟踪
 *
 * SetPosition只把目标发出去，软件此前再没看过一眼有没有走到——
 * 上位机区分不了"执行中"和"已到位"。这条用例验的是补上的那一段：
 * 什么时候算到位、什么不算、没到怎么办、停了之后还算不算。
 *
 * 被测配置同S10：限位±45°、减速比8、方向-1、零点在1.0转，所以
 *     角度 = -(反馈转数 - 1.0) × 45
 * 目标取11.25°，对应反馈0.75转，两边都是二进制精确值。
 *
 * 到位判定要求"在容差内"且"停稳"同时成立并持续100ms，所以
 * 只有能注入非零速度才测得出"穿过目标不算到位"那一条。
 * ------------------------------------------------------------------ */

#define ARRIVE_TEST_TARGET_DEG   11.25f   /* 对应反馈0.75转 */
#define ARRIVE_TEST_POS_REV       0.75f
#define ARRIVE_TEST_TIMEOUT_MS    3000U   /* 与motor_manager.c一致 */
#define ARRIVE_TEST_TIMEOUT_MAX   6000U

static void TestPositionArrival(void)
{
    TestPrint("\r\n== SIM 12: POSITION ARRIVAL TRACKING ==\r\n");

    MotorManager_Status status;

    /* 先停下、重设零点，把前提摆干净 */
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    Pump(2400U, STW_STATE_IDLE, 1.0f);

    Report("S12.1 zero set",
           MotorManager_SetZero(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    /* 位置模式：先按P进入保持，再给目标 */
    Report("S12.2 position hold accepted",
           MotorManager_StartPosition(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    /* 清发送记录必须在PumpUntil之前，和BringAllToPositionHold同一个道理：
     * PumpUntil按"记录里有没有SET_AXIS_STATE(CLOSED_LOOP)"决定喂哪个状态，
     * 而这份记录是跨用例累积的——S10、S11各跑过一次速度启动，
     * 节点8的闭环帧早就在里面了。不清的话第一拍就喂CLOSED_LOOP，
     * 而位置启动要求驱动器先报IDLE，会立刻中止，并登记一次永远确认不了的停止；
     * 此后每个SetPosition都被STOP_PENDING挡下，整节都测不到到位跟踪。
     */
    SimCan_ClearLog();
    (void)PumpUntil(&saw_position_ready, 1.0f);
    Pump(120U, STW_STATE_CLOSED_LOOP, 1.0f);

    ClearEvents();
    SimCan_ClearLog();

    Report("S12.3 target accepted",
           MotorManager_SetPosition(TEST_NODE_ID, ARRIVE_TEST_TARGET_DEG),
           MOTOR_MGR_ACCEPTED_SENT);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S12.4 tracking a target", status.position_commanded, 1);
    Report("S12.5 not arrived yet", status.position_arrived, 0);
    ReportFloat("S12.6 target recorded",
                status.position_target_deg, ARRIVE_TEST_TARGET_DEG);

    /* 停在目标角度上、但转速不为0：这是"穿过目标"那一瞬间的样子。
     * 只看角度的话它和"稳稳停住"完全一样，必须靠转速把它挡掉。
     */
    PumpWithVelocity(80U, STW_STATE_CLOSED_LOOP,
                     ARRIVE_TEST_POS_REV, 0.1f);
    Report("S12.7 moving through target is not arrival", saw_reached, 0);

    /* 真正停稳：同样的角度，转速回0 */
    Pump(200U, STW_STATE_CLOSED_LOOP, ARRIVE_TEST_POS_REV);
    Report("S12.8 arrived once settled", saw_reached, 1);
    ReportFloat("S12.9 arrived angle reported",
                arrival_angle_deg, ARRIVE_TEST_TARGET_DEG);
    ReportFloat("S12.10 arrived target reported",
                arrival_target_deg, ARRIVE_TEST_TARGET_DEG);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S12.11 status says arrived", status.position_arrived, 1);
    ReportFloat("S12.12 error at target", status.position_error_deg, 0.0f);

    /* 被外力推出容差带：退回角度0（离目标11.25°）。
     * 判定离开用的是更宽的1.5°阈值，11.25°远超，必定报。
     */
    ClearEvents();
    Pump(120U, STW_STATE_CLOSED_LOOP, 1.0f);

    Report("S12.13 departure reported", saw_departed, 1);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S12.14 status no longer arrived", status.position_arrived, 0);
    Report("S12.15 target still tracked", status.position_commanded, 1);

    /* 回到目标内：应当重新报一次到位。去抖靠的是"到位1.0°、离开1.5°"
     * 这两个不同的阈值，不是靠只报一次——只报一次的话，
     * 关节被推一下又回来，上位机就再也看不到它回来了。
     */
    ClearEvents();
    Pump(200U, STW_STATE_CLOSED_LOOP, ARRIVE_TEST_POS_REV);
    Report("S12.16 re-arrival reported", saw_reached, 1);
    Report("S12.17 re-arrival not duplicated", reached_count, 1);

    /* 超时：换一个够不着的目标，然后一动不动。
     * 目标-30°对应反馈1.6667转，而反馈一直停在0.75转。
     */
    ClearEvents();

    /* 换目标会重新计时（StartArrivalTracking带的就是受理那一刻的tick），
     * 所以起点必须打在SetPosition之前——道理同S3：
     * TestPrint里有一句无条件的HAL_Delay(10U)，起点打在下面那两个Report
     * 之后就会晚二十几毫秒，量出来的elapsed跟着少二十几毫秒，
     * S12.21（elapsed >= ARRIVE_TEST_TIMEOUT_MS）会稳定判成"提前超时"。
     */
    uint32_t begin = HAL_GetTick();
    Report("S12.18 far target accepted",
           MotorManager_SetPosition(TEST_NODE_ID, -30.0f),
           MOTOR_MGR_ACCEPTED_SENT);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    ReportFloat("S12.19 new target replaced old",
                status.position_target_deg, -30.0f);

    while (saw_not_reached == 0U &&
           (uint32_t)(HAL_GetTick() - begin) < WAIT_BOUND_MS)
    {
        /* 心跳和反馈照常：任何一个陈旧都会让跟踪被清掉，
         * 测到的就变成"跟踪作废"而不是"到位超时"。
         */
        InjectHeartbeat(TEST_NODE_ID, STW_STATE_CLOSED_LOOP);
        InjectEncoder(TEST_NODE_ID, ARRIVE_TEST_POS_REV, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }

    uint32_t elapsed = (uint32_t)(HAL_GetTick() - begin);

    Report("S12.20 timeout reported", saw_not_reached, 1);
    Report("S12.21 not before the timeout",
           (elapsed >= ARRIVE_TEST_TIMEOUT_MS) ? 1 : 0, 1);
    Report("S12.22 not long after it",
           (elapsed <= ARRIVE_TEST_TIMEOUT_MAX) ? 1 : 0, 1);
    ReportFloat("S12.23 timeout angle reported",
                arrival_angle_deg, ARRIVE_TEST_TARGET_DEG);

    char note[64];
    snprintf(note, sizeof(note), "elapsed=%lu ms", (unsigned long)elapsed);
    ReportNote("S12 elapsed", note);

    /* 超时只说"还没到"，不等于"不会到了"：目标还在跟，
     * 真到了仍然要报REACHED。这里不中止跟踪是有意的——
     * 一旦中止，一台慢慢爬过去的电机到了也不会有人知道。
     */
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S12.24 timeout did not stop tracking", status.position_commanded, 1);
    Report("S12.25 still not arrived", status.position_arrived, 0);

    ClearEvents();

    /* 把反馈推到-30°对应的位置（1.0 + 30/45 = 1.6667转）。
     * 这个值不是二进制精确值，但它只用来触发到位，断言的是事件本身
     * 而不是角度数值，所以这里不需要精确。
     */
    Pump(200U, STW_STATE_CLOSED_LOOP, 1.6666667f);
    Report("S12.26 late arrival still reported", saw_reached, 1);

    /* 停止流程一登记，这次目标就作废：再报"没到位"没有意义，
     * 因为电机是"被命令停下"的。
     */
    ClearEvents();
    (void)MotorManager_RequestStop(TEST_NODE_ID);
    MotorManager_Process();

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S12.27 stop cancels tracking", status.position_commanded, 0);
    Report("S12.28 stop does not report departure", saw_departed, 0);

    Pump(2400U, STW_STATE_IDLE, 1.6666667f);
}

/* ------------------------------------------------------------------
 * 用例13：节点健康——上下线、驱动错误、反馈丢失
 * ------------------------------------------------------------------ */

/* 心跳超时是1秒，多等一点余量再断言。
 * 反馈超时是500ms，所以这个值必须**短于**上面那个：长了节点会整个掉线，
 * 那就变成在测NODE_OFFLINE，而不是"心跳还在、只是不报位置了"。
 */
#define HEALTH_OFFLINE_WAIT_MS    1400U
#define HEALTH_FEEDBACK_WAIT_MS    700U

/* 推入一段时间，期间心跳带指定的错误码、位置反馈照常。 */
static void PumpAxisError(uint32_t ms, uint8_t axis_state,
                          float position_rev, uint32_t axis_error)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        InjectHeartbeatWithError(TEST_NODE_ID, axis_state, axis_error);
        InjectEncoder(TEST_NODE_ID, position_rev, 0.0f);
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

static void TestNodeHealth(void)
{
    MotorManager_Status status;

    /* 起点：S12结束时这台电机在线、IDLE、零点在1.6667转。
     * 先把这个前提确认一遍，后面几条都建立在它上面。
     */
    ClearEvents();
    Pump(120U, STW_STATE_IDLE, 1.6666667f);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.1 start online with zero", status.online, 1);
    Report("S13.2 start has a zero", status.zero_valid, 1);
    /* 一直没有掉线过，这一轮不该冒出任何上下线边沿。
     * 判据是边沿而不是"当前在不在线"，这条就是钉它的。
     */
    Report("S13.3 steady state has no edge",
           (long)(online_count + offline_count), 0);
    Report("S13.4 steady state has no error", axis_error_count, 0);

    /* ---- 掉线 ---- */

    ClearEvents();
    PumpSilent(HEALTH_OFFLINE_WAIT_MS);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.5 idle offline is reported", saw_node_offline, 1);
    Report("S13.6 reported exactly once", offline_count, 1);
    Report("S13.7 offline clears the zero", status.zero_valid, 0);
    Report("S13.8 status shows offline now", status.online, 0);

    /* 继续静默：还是离线，但已经报过了，不能再报 */
    PumpSilent(600U);
    Report("S13.9 stays offline, not re-reported", offline_count, 1);
    Report("S13.10 no spurious online", online_count, 0);

    /* ---- 回来 ---- */

    ClearEvents();
    Pump(120U, STW_STATE_IDLE, 1.6666667f);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.11 recovery is reported", saw_node_online, 1);
    Report("S13.12 recovery reported once", online_count, 1);
    Report("S13.13 zero still gone after recovery", status.zero_valid, 0);
    Report("S13.14 event told us there is no zero", node_online_zero_valid, 0);

    /* "零点作废"必须落到实处，不能只是状态位上写个0：
     * 速度起不来，而且返回的正是NO_ZERO那一条。
     */
    Report("S13.15 speed blocked until re-Z",
           MotorManager_StartVelocity(TEST_NODE_ID, 1.0f),
           MOTOR_MGR_REJECTED_NO_ZERO);

    /* ---- 驱动器错误码（空闲时）---- */

    ClearEvents();
    PumpAxisError(120U, STW_STATE_IDLE, 1.6666667f, 5U);

    Report("S13.16 idle axis error is reported", saw_axis_error, 1);
    Report("S13.17 error code carried", (long)last_axis_error, 5);
    Report("S13.18 reported once, not every pass", axis_error_count, 1);

    /* 同一个码持续上报不再触发——每轮一条会把串口刷爆 */
    PumpAxisError(300U, STW_STATE_IDLE, 1.6666667f, 5U);
    Report("S13.19 same code is not re-reported", axis_error_count, 1);

    /* 换了码就是新信息，要报 */
    PumpAxisError(120U, STW_STATE_IDLE, 1.6666667f, 9U);
    Report("S13.20 changed code reports again", axis_error_count, 2);
    Report("S13.21 changed code value carried", (long)last_axis_error, 9);

    /* 报错本身不改控制状态：一台空闲的电机不该被这条事件动到 */
    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.22 error alone schedules no stop", status.stop_pending, 0);
    Report("S13.23 error alone does not run it", status.run_requested, 0);

    /* 错误被清掉也算一次变化，否则"故障还在不在"就查不出来了 */
    PumpAxisError(120U, STW_STATE_IDLE, 1.6666667f, 0U);
    Report("S13.24 cleared error is reported too", axis_error_count, 3);
    Report("S13.25 cleared code is zero", (long)last_axis_error, 0);

    /* ---- 位置反馈丢失：空闲模式只上报 ---- */

    ClearEvents();
    Pump(120U, STW_STATE_IDLE, 1.6666667f);

    PumpHeartbeatOnly(HEALTH_FEEDBACK_WAIT_MS, STW_STATE_IDLE);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.26 feedback loss is reported", saw_feedback_lost, 1);
    Report("S13.27 feedback loss reported once", feedback_lost_count, 1);
    Report("S13.28 node is still online", status.online, 1);
    Report("S13.29 offline is not what fired", offline_count, 0);
    /* 空闲时不停机：没有正在跑的闭环可以放开 */
    Report("S13.30 idle: no stop scheduled", status.stop_pending, 0);

    /* 反馈恢复不发事件（这一步只是确认不会重复报上一次的丢失）。
     * 恢复与否看STATUS里的feedback_fresh，它是要轮询的量，不是事件。
     */
    Pump(200U, STW_STATE_IDLE, 1.6666667f);
    Report("S13.31 recovery does not re-report", feedback_lost_count, 1);

    /* 恢复之后再断一次，要能重新报 */
    ClearEvents();
    PumpHeartbeatOnly(HEALTH_FEEDBACK_WAIT_MS, STW_STATE_IDLE);
    Report("S13.32 a second loss reports again", saw_feedback_lost, 1);

    /* ---- 位置反馈丢失：速度模式必须真的停 ---- */

    ClearEvents();
    Pump(120U, STW_STATE_IDLE, 1.6666667f);
    Report("S13.33 re-zero accepted",
           MotorManager_SetZero(TEST_NODE_ID), MOTOR_MGR_ACCEPTED);

    (void)MotorManager_StartVelocity(TEST_NODE_ID, 1.0f);
    (void)PumpUntil(&saw_speed_ready, 1.6666667f);
    Report("S13.34 speed mode is running", saw_speed_ready, 1);

    ClearEvents();
    PumpHeartbeatOnly(HEALTH_FEEDBACK_WAIT_MS, STW_STATE_CLOSED_LOOP);

    (void)MotorManager_GetStatus(TEST_NODE_ID, &status);
    Report("S13.35 speed: feedback loss reported", saw_feedback_lost, 1);
    Report("S13.36 speed: stop was scheduled", status.stop_pending, 1);
    /* 关键：这次停机必须是反馈丢失触发的，不是越限保护顺手做的。
     * 丢反馈会让越限保护失明（SpeedRunTripsLimit拿不到新鲜反馈就不判），
     * 所以这里也不能出现越限事件。
     */
    Report("S13.37 not the limit protection", saw_limit_tripped, 0);
    /* 心跳一直没断，所以也不是掉线导致的 */
    Report("S13.38 not a node dropout", offline_count, 0);

    ClearEvents();
    Pump(2400U, STW_STATE_IDLE, 1.6666667f);
    Report("S13.39 speed: stop was confirmed", saw_idle_confirmed, 1);
}

/* ------------------------------------------------------------------
 * 用例14：GROUP分批发送
 *
 * 针对的是一个真实的缺陷：整组目标原先是一口气连着发完的，而发送FIFO
 * 只有3格（main.c的TxFifoQueueElmtsNbr）、1Mbps下一帧占线约110微秒。
 * 所以只要目标超过3台，第4帧必定撞上队列满，剩下的当场放弃——
 * 八台时永远只发得出去3台。
 *
 * 模拟层没有FIFO，SimCan_SetSendResult对每一条发送给的都是同一个答案，
 * 造不出"前三帧成功、第四帧失败"这种逐帧序列。所以这里测的不是FIFO的
 * 深度，而是分批状态机自己的契约：**队列满时不放弃、下一拍接着发、
 * 队列一恢复就把剩下的全部补上**。这正是旧实现缺的那一条，
 * 也是这个模拟层能忠实复现的部分。
 * ------------------------------------------------------------------ */

#define GROUP_TEST_NODES   8U
#define GROUP_TEST_PER_BUS 4U
#define GROUP_ZERO_REV     1.0f
#define GROUP_BASE_DEG     9.0f   /* 第一台的目标角度，之后每台递增1° */

/* 八台，每条总线四台。方向取+1、减速比8，和生产默认表一致，
 * 这样目标转数就是"零点 + 角度/45"，用例里的期望值一眼能算出来。
 * 角度限位也与生产默认表一致（±45°），免得配置一改用例静默失效。
 */
static const MotorConfig group_config[GROUP_TEST_NODES] = {
    { .node_id = 1U, .bus_index = 0U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 2U, .bus_index = 0U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 3U, .bus_index = 0U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 4U, .bus_index = 0U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 5U, .bus_index = 1U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 6U, .bus_index = 1U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 7U, .bus_index = 1U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f },
    { .node_id = 8U, .bus_index = 1U, .gear_ratio = 8.0f, .direction = 1.0f,
      .min_angle_deg = -45.0f, .max_angle_deg = 45.0f,
      .max_velocity_rev_s = 3.0f }
};

/* 按总线下标注入。既有的InjectHeartbeat/InjectEncoder固定发在
 * TEST_BUS_INDEX上，单总线用例够用；这一组要覆盖两条总线，
 * 所以另开一对而不是给老的加参数——改老的要动几十个调用点。
 */
static void InjectHeartbeatOn(uint8_t bus_index, uint8_t node_id,
                              uint8_t axis_state)
{
    uint8_t data[8] = {0};
    data[4] = axis_state;

    if (SimCan_PushRx(bus_index,
                      ((uint32_t)node_id << 5U) | STW_CMD_HEARTBEAT,
                      data, 8U) == 0U)
    {
        ReportNote("RX QUEUE FULL", "group heartbeat dropped");
    }
}

static void InjectEncoderOn(uint8_t bus_index, uint8_t node_id,
                            float position_rev)
{
    uint8_t data[8];
    float velocity_rev_s = 0.0f;

    memcpy(data, &position_rev, sizeof(float));
    memcpy(data + 4, &velocity_rev_s, sizeof(float));

    if (SimCan_PushRx(bus_index,
                      ((uint32_t)node_id << 5U) | STW_CMD_ENCODER_ESTIMATES,
                      data, 8U) == 0U)
    {
        ReportNote("RX QUEUE FULL", "group encoder dropped");
    }
}

/* 给全部八台注入心跳和位置反馈，并推进管理模块。
 * 八台是并行推的，所以墙钟时间和单台差不多——它们本来就同时在线。
 */
static void PumpAll(uint32_t ms, uint8_t axis_state, float position_rev)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
        {
            InjectHeartbeatOn(group_config[i].bus_index,
                              group_config[i].node_id, axis_state);
            InjectEncoderOn(group_config[i].bus_index,
                            group_config[i].node_id, position_rev);
        }
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* 只推进时间、只调Process，一帧都不注入。
 * 用来观察"没有任何节点出现"时的行为——用PumpAll的话它自己就把
 * 八台都喂成在线了，保护测试会变成自证。
 */
static void PumpQuiet(uint32_t ms)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* 把全部八台推到"已进入闭环"。
 * 每台各自决定该回IDLE还是CLOSED_LOOP：启动流程先要看到IDLE，
 * 等这一台的闭环请求真的发出去了才认CLOSED_LOOP。
 * 用发送记录判断而不是靠延时猜——猜错会让用例变成偶尔失败，那比直接失败更难查。
 */
static void PumpAllToClosedLoop(uint32_t ms, float position_rev)
{
    uint32_t begin = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - begin) < ms)
    {
        for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
        {
            uint8_t node = group_config[i].node_id;

            InjectHeartbeatOn(group_config[i].bus_index, node,
                              SimCan_SentAxisState(node,
                                                   STW_STATE_CLOSED_LOOP) != 0U
                                  ? STW_STATE_CLOSED_LOOP : STW_STATE_IDLE);
            InjectEncoderOn(group_config[i].bus_index, node, position_rev);
        }
        MotorManager_Process();
        HAL_Delay(1U);
    }
}

/* 把八台全部推到"已设零点、位置保持中"。返回是否八台都受理。
 * GROUP只有在每一台都满足条件时才受理，所以这个返回值本身
 * 就是后面那条断言的前提。
 */
static uint8_t BringAllToPositionHold(float position_rev)
{
    uint8_t accepted = 1U;

    /* 清发送记录必须排在最前面，否则下面那句判断会误判。
     * PumpAllToClosedLoop靠"有没有发过SET_AXIS_STATE(CLOSED_LOOP)"决定该回
     * 哪个状态给驱动器。节点8前面十几条用例一直在用，记录里早就有它的
     * 闭环帧了，不清的话第一次心跳就报CLOSED_LOOP，而启动流程要求
     * 进闭环之前驱动器必须是IDLE——它会直接中止，八台一台都起不来。
     */
    SimCan_ClearLog();

    /* 先停：上一轮遗留的运行标记会把这一轮的目标挡在BUSY/POSITION_MODE上 */
    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        (void)MotorManager_RequestStop(group_config[i].node_id);
    }
    PumpAll(2400U, STW_STATE_IDLE, position_rev);

    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        if (MotorManager_SetZero(group_config[i].node_id) != MOTOR_MGR_ACCEPTED)
        {
            accepted = 0U;
        }
    }

    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        if (MotorManager_StartPosition(group_config[i].node_id)
            != MOTOR_MGR_ACCEPTED)
        {
            accepted = 0U;
        }
    }

    /* 启动总超时是3秒，这里给一半，够了就说明八台都进了闭环 */
    PumpAllToClosedLoop(1500U, position_rev);

    return accepted;
}

/* 组好一组"每台角度都不一样"的目标。
 * 角度各不相同是刻意的：分批发送最容易出的错是下标串位，
 * 每台目标都一样的话，串了位也看不出来。
 */
static void BuildGroupTargets(MotorManager_GroupTarget *targets)
{
    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        targets[i].node_id = group_config[i].node_id;
        targets[i].angle_deg = GROUP_BASE_DEG + (float)i;
    }
}

static void TestGroupSend(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2)
{
    TestPrint("\r\n== SIM 14: GROUP BATCHED SEND ==\r\n");

    /* 换上八台的表。不切回单台表：S14是最后一条用例，
     * 而且它自己会把电机状态收拾干净。
     */
    if (MotorManager_InitWithConfig(group_config, GROUP_TEST_NODES,
                                    can1, can2) != HAL_OK)
    {
        /* 用ReportNote而不是Report：它只在失败路径上执行，
         * 记成断言的话，静态数出来的条数会比跑出来的PASS/FAIL行数多一条，
         * 每次对账都要重新解释一遍。
         */
        ReportNote("S14.0 reinit with eight nodes", "FAILED, S14 SKIPPED");
        return;
    }

    Report("S14.1 eight nodes bound",
           MotorManager_GetNodeCount(), GROUP_TEST_NODES);

    /* ---- 一次都没出现过的节点，停止流程一帧都不发 ----
     *
     * 必须排在任何心跳注入之前：这一步的前提就是"八台全都还没被看见"。
     * 换表时InitWithConfig已经把节点表清空重建（heartbeat_valid归零），
     * 但接收队列里可能还压着上一条用例没取走的帧，取出来就会把这台
     * 变成"已经在线"，所以先清队列。
     *
     * 这条保护对应的是真机上的现实：配置表有8条，接了的可能只有2台。
     * 没有它，STOP ALL会给不存在的节点发IDLE，而AutoRetransmission开着，
     * 大约32次无ACK重传就能把那条总线打进bus-off。
     */
    SimCan_ClearRx();
    SimCan_ClearLog();

    (void)MotorManager_RequestStopAll();
    PumpQuiet(60U);

    Report("S14.1a never-seen nodes get no frame",
           (long)SimCan_TxAcceptedCount(), 0L);

    /* 登记本身仍然是受理的（停止接口刻意不做在线检查），
     * 卡在SEND里等总超时，由STOP_UNCONFIRMED如实报出来。
     * 断言这个是为了说明"不发帧"不等于"没登记"。
     */
    Report("S14.1b stop is still pending", MotorManager_AnyStopPending(), 1);

    /* 收拾干净：这一步登记了八台的停止任务，不清掉的话后面
     * BringAllToPositionHold一路都是STOP_PENDING。
     * 总超时2秒，跑过它就会自己转成FAILED，不再占用。
     */
    PumpQuiet(2100U);
    Report("S14.1c stop timed out", MotorManager_AnyStopPending(), 0);

    Report("S14.2 all reach position hold",
           BringAllToPositionHold(GROUP_ZERO_REV), 1);

    MotorManager_GroupTarget targets[GROUP_TEST_NODES];
    MotorManager_Result reason = MOTOR_MGR_ACCEPTED;
    uint8_t fail_index = 0U;
    uint8_t sent_out = 99U;
    uint8_t prog_sent = 0U;
    uint8_t prog_total = 0U;

    BuildGroupTargets(targets);
    ClearEvents();
    SimCan_ClearLog();

    /* ---- 队列一直满：受理了但一帧都发不出去 ---- */

    /* 两条总线都先按"队列满"回答。旧实现到这里会返回"只发出去一部分"
     * 并把剩下的目标当场丢掉，那就是八台缺台的原因。
     */
    SimCan_SetSendResult(0U, HAL_BUSY);
    SimCan_SetSendResult(1U, HAL_BUSY);

    Report("S14.3 group accepted",
           MotorManager_SetGroupPositions(targets, GROUP_TEST_NODES,
                                          &reason, &fail_index, &sent_out),
           MOTOR_MGR_GROUP_SENDING);
    /* 受理不等于发出去：这一刻确实一帧都没发 */
    Report("S14.4 nothing sent at accept time", sent_out, 0);
    Report("S14.5 progress says sending",
           MotorManager_GroupSendProgress(&prog_sent, &prog_total), 1);
    Report("S14.6 progress total", prog_total, GROUP_TEST_NODES);
    Report("S14.7 progress sent", prog_sent, 0);

    /* 跑一小段，远不到500ms的总超时：必须还在发，不能就此收场 */
    PumpAll(200U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);
    Report("S14.8 still sending while the queue is full",
           MotorManager_GroupSendProgress(&prog_sent, &prog_total), 1);
    Report("S14.9 has not given up",
           (long)(saw_group_sent + saw_group_incomplete), 0);
    /* SimCan_TxAcceptedCount返回uint32_t，Report收long，显式转换避开-Wsign-conversion */
    Report("S14.10 nothing reached the bus",
           (long)SimCan_TxAcceptedCount(), 0);

    /* ---- 队列恢复：剩下的必须全部补上 ---- */

    SimCan_SetSendResult(0U, HAL_OK);
    SimCan_SetSendResult(1U, HAL_OK);
    PumpAll(150U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);

    Report("S14.11 group completed", saw_group_sent, 1);
    Report("S14.12 completed exactly once", group_sent_count, 1);
    Report("S14.13 all eight sent", last_group_sent, GROUP_TEST_NODES);
    Report("S14.14 total matches", last_group_total, GROUP_TEST_NODES);
    Report("S14.15 never reported incomplete", saw_group_incomplete, 0);
    Report("S14.16 no longer sending",
           MotorManager_GroupSendProgress(&prog_sent, &prog_total), 0);

    /* 每一台收到的是自己那个角度，不是邻居的 */
    uint8_t matched = 0U;
    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        /* 和PrepareTarget用同样的运算顺序，避免浮点结合律带来的假失败 */
        float expect_rev = GROUP_ZERO_REV
                         + group_config[i].direction
                           * (GROUP_BASE_DEG + (float)i)
                           * group_config[i].gear_ratio / 360.0f;

        if (SimCan_SentValue(STW_CMD_SET_POSITION, group_config[i].node_id,
                             expect_rev) != 0U)
        {
            matched++;
        }
    }
    Report("S14.17 every node got its own target", matched, GROUP_TEST_NODES);

    /* 到位跟踪要逐台登记：分批发送很容易漏登记，
     * 那样电机照常动，上位机却永远等不到到位事件。
     */
    uint8_t tracking = 0U;
    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        MotorManager_Status status;

        if (MotorManager_GetStatus(group_config[i].node_id, &status)
                == MOTOR_MGR_ACCEPTED &&
            status.position_commanded != 0U)
        {
            tracking++;
        }
    }
    Report("S14.18 arrival tracking per node", tracking, GROUP_TEST_NODES);

    /* ---- 队列再也不恢复：按总超时收场 ---- */

    SimCan_SetSendResult(0U, HAL_BUSY);
    SimCan_SetSendResult(1U, HAL_BUSY);
    ClearEvents();
    SimCan_ClearLog();

    Report("S14.19 second group accepted",
           MotorManager_SetGroupPositions(targets, GROUP_TEST_NODES,
                                          &reason, &fail_index, &sent_out),
           MOTOR_MGR_GROUP_SENDING);

    PumpAll(100U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);
    Report("S14.20 not given up early", saw_group_incomplete, 0);

    uint32_t begin = HAL_GetTick();
    while (saw_group_incomplete == 0U &&
           (uint32_t)(HAL_GetTick() - begin) < WAIT_BOUND_MS)
    {
        PumpAll(20U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);
    }
    uint32_t elapsed = (uint32_t)(HAL_GetTick() - begin);

    Report("S14.21 gave up on timeout", saw_group_incomplete, 1);
    Report("S14.22 reported incomplete exactly once", group_incomplete_count, 1);
    Report("S14.23 nothing got out", last_group_sent, 0);
    Report("S14.24 total still eight", last_group_total, GROUP_TEST_NODES);
    Report("S14.25 reason is queue full",
           last_group_reject, MOTOR_MGR_REJECTED_TX_BUSY);
    Report("S14.26 names a node from the group",
           last_group_node, group_config[0].node_id);
    Report("S14.27 gave up well before the bound",
           (long)(elapsed < WAIT_BOUND_MS), 1);

    /* ---- 一组还在发时，第二组必须被挡住 ---- */

    SimCan_SetSendResult(0U, HAL_BUSY);
    SimCan_SetSendResult(1U, HAL_BUSY);
    ClearEvents();

    Report("S14.28 group accepted",
           MotorManager_SetGroupPositions(targets, GROUP_TEST_NODES,
                                          &reason, &fail_index, &sent_out),
           MOTOR_MGR_GROUP_SENDING);
    Report("S14.29 second group refused",
           MotorManager_SetGroupPositions(targets, GROUP_TEST_NODES,
                                          &reason, &fail_index, &sent_out),
           MOTOR_MGR_GROUP_REJECTED);
    Report("S14.30 refusal reason",
           reason, MOTOR_MGR_REJECTED_GROUP_BUSY);
    Report("S14.31 the running group was not disturbed",
           MotorManager_GroupSendProgress(&prog_sent, &prog_total), 1);

    /* 放开队列让它跑完，免得把"还在发的一组"留给后面的用例 */
    SimCan_SetSendResult(0U, HAL_OK);
    SimCan_SetSendResult(1U, HAL_OK);
    PumpAll(150U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);
    Report("S14.32 recovered and completed", saw_group_sent, 1);

    /* ---- 发送途中登记停止：整组中止，已经发出的不追回 ---- */

    ClearEvents();
    SimCan_ClearLog();

    Report("S14.33 group accepted",
           MotorManager_SetGroupPositions(targets, GROUP_TEST_NODES,
                                          &reason, &fail_index, &sent_out),
           MOTOR_MGR_GROUP_SENDING);

    /* 先让它确实发出去几台：节拍是2毫秒一帧，跑10毫秒足够出去几帧 */
    PumpAll(10U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);

    uint8_t mid_sent = 0U;
    (void)MotorManager_GroupSendProgress(&mid_sent, &prog_total);
    Report("S14.34 some targets already went out",
           (long)(mid_sent > 0U), 1);

    for (uint8_t i = 0U; i < GROUP_TEST_NODES; i++)
    {
        (void)MotorManager_RequestStop(group_config[i].node_id);
    }

    /* 这里必须回CLOSED_LOOP，不能回IDLE。
     * RequestStop的第一次发送尝试是立即的（stop_attempt_tick被设成
     * begin-20ms），所以喂IDLE心跳的话，停止流程只要两三毫秒就能走完
     * SEND→DRAIN→CONFIRM并把stop_step清回NONE；而GROUP的下一拍最多要等
     * 2毫秒。两者赛跑，谁先到不确定，断言就会时对时错。
     * 一直回CLOSED_LOOP时停止确认的前提（"收到IDLE心跳"）永远不成立，
     * stop_step会停在CONFIRM，于是"下一拍必定撞上STOP_PENDING"才是确定的。
     */
    PumpAll(40U, STW_STATE_CLOSED_LOOP, GROUP_ZERO_REV);

    Report("S14.35 group aborted by the stop", saw_group_incomplete, 1);
    Report("S14.36 reason is stop pending",
           last_group_reject, MOTOR_MGR_REJECTED_STOP_PENDING);
    Report("S14.37 did not silently finish",
           (long)(last_group_sent < GROUP_TEST_NODES), 1);
    /* 整组中止只管"剩下的不再发"，已经入队的那几台照常执行自己的目标。
     * 想连它们一起收场要另外发STOP——这正是"只上报不自停"那条策略。
     */
    Report("S14.38 already-sent stays sent", last_group_sent, mid_sent);

    /* 收尾：让八台的停止都确认掉，别把一堆在停的电机留在那儿 */
    PumpAll(2400U, STW_STATE_IDLE, GROUP_ZERO_REV);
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

    /* 上电之后一帧都没收到时，不该冒出任何节点健康事件。
     * 这是"判据是边沿"那条设计的哨兵：如果Health改成按当前值报，
     * 八台电机在总线还没起来的时候会各刷一条掉线。
     * 只能在这里测——跑过任何一次Pump之后节点就已经在线了。
     */
    ClearEvents();
    MotorManager_Process();
    Report("S0.4 quiet before the first heartbeat",
           (long)(saw_node_offline + saw_node_online + saw_axis_error), 0);

    /* 速度模式要求先设零点，而S1才会设——"没零点就被拒"这条只能在这里测。
     * 晚于S1再想造这个状态，就得把整张表重新初始化，代价大得多。
     * 先让节点上线：启动的前置检查里失联排在缺零点前面，节点离线的话
     * 返回的是OFFLINE，根本走不到零点那一步。
     */
    Pump(120U, STW_STATE_IDLE, 1.0f);

    MotorManager_Status status;
    Report("S0.5 status readable",
           MotorManager_GetStatus(TEST_NODE_ID, &status), MOTOR_MGR_ACCEPTED);
    Report("S0.6 online but no zero", status.zero_valid, 0);
    Report("S0.7 speed needs a zero",
           MotorManager_StartVelocity(TEST_NODE_ID, 1.0f),
           MOTOR_MGR_REJECTED_NO_ZERO);

    TestDirectionConversion();
    TestSpeedLimit();
    TestStuckQueueTotalTimeout();
    TestCancelDuringStart();
    TestPositionStuckQueue();
    TestSpeedDirectionAndEvent();
    TestStopDrainOrdering();
    TestStopDrainNeverCompletes();
    TestStartupZeroNotRecorded();
    TestSpeedLimitProtection();
    TestHostLinkWatchdog();
    TestPositionArrival();
    TestNodeHealth();
    TestGroupSend(can1, can2);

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
