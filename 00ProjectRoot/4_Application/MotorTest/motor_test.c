#include "motor_test.h"
#include "motor_manager.h"
#include "bsp_uart.h" /* 串口字节由板级中断缓冲区提供 */
#include "main.h" /* 应用决定LED提示，设备驱动不依赖板载LED */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h> /* strtol、strtof：把文字转换为数字 */
#include <ctype.h>  /* isspace：判断空格和换行等字符 */
#include <errno.h>  /* 检查数字转换是否超出范围 */

/* 单字符命令（S/R/X/Z/P/+/-/0）不带ID时操作哪台电机。
 * 这是本层的输入习惯，不是电机配置：节点ID、通道、减速比等在
 * motor_config.c里，这里写死一个默认值不影响配置表的权威性。
 */
#define DEFAULT_NODE_ID       8U

/* S/R使用的固定速度。它必须不超过配置表里的max_velocity_rev_s，
 * 否则管理模块会以MOTOR_MGR_REJECTED_SPEED_LIMIT拒绝，S/R就再也起不来。
 * 当前两者都是3转/秒，正好等于上限（判定是"大于上限才拒绝"）。
 */
#define TEST_SPEED_REV_S      3.0f
#define PRINT_PERIOD_MS       1000U

/* 本层只负责串口文本：收字节、拼行、解析、格式化输出。
 * 电机配置、状态机、CAN收发和运行状态全部由motor_manager持有，
 * 这里只通过它的同步返回值和事件回调决定打印什么。
 */

static UART_HandleTypeDef *test_uart;
static uint32_t print_tick;
static uint8_t print_index;
/* 串口逐字节到达，先存满一行，再解释指令 */
static char uart_line[64];
static uint8_t uart_line_length = 0U;

/* 指令过长时，丢弃整行，避免执行被截断的命令 */
static uint8_t uart_line_overflow = 0U;

/* 板级缓冲区溢出，本行已经有字节丢失，同样必须丢弃整行：
 * 否则"POS 8 15"被截断成"POS 8 1"后仍是一条合法指令，会被照常执行。
 */
static uint8_t uart_line_lost = 0U;

/* 只入队，不等发完：主循环不会被长输出（STATUS ALL之类）卡住，
 * 期间的CAN反馈和启停流程照常推进。
 * 整条放不下时BSP会整条丢弃并计数，空间恢复后自己补一句提示。
 */
static void UART_Print(const char *text)
{
    (void)BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

/* 指令回复加节点前缀，便于区分是哪台电机的结果。 */
static void Motor_Print(uint8_t node_id, const char *message)
{
    char text[160];
    snprintf(text, sizeof(text), "ID=%u %s",
             (unsigned int)node_id, message);
    UART_Print(text);
}

/* ------------------------------------------------------------------
 * 同步返回值 -> 提示文字
 *
 * 管理模块只回"受理/拒绝及原因"，措辞由本层决定：
 * 同一个原因在不同命令下的说法不一样，例如"已在运行"对P是
 * "SEND X BEFORE P"，对Z是"SEND X BEFORE Z"，因此分开成几个映射函数。
 * ------------------------------------------------------------------ */

/* 前台检查失败的原因，POS和GROUP两处措辞完全一致，集中在这里。
 * 返回的文字已经带CRLF：调用方直接交给Motor_Print，
 * 漏掉换行会让下一条输出粘在同一行上。
 */
static const char *TargetRejectText(MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_REJECTED_STOP_PENDING: return "STOP NOT CONFIRMED\r\n";
        case MOTOR_MGR_REJECTED_BUSY:         return "POSITION STARTING: WAIT READY\r\n";
        case MOTOR_MGR_REJECTED_NO_ZERO:      return "SET ZERO FIRST: X THEN Z\r\n";
        case MOTOR_MGR_REJECTED_NEEDS_P:      return "SEND P FIRST\r\n";
        case MOTOR_MGR_REJECTED_NOT_READY:    return "POSITION CONTROL NOT READY\r\n";
        case MOTOR_MGR_REJECTED_NO_FEEDBACK:  return "NO FRESH POSITION\r\n";
        /* 角度限位来自该电机的固定配置，不再是一个全局测试常量 */
        case MOTOR_MGR_REJECTED_RANGE:        return "TARGET OUT OF ANGLE LIMIT\r\n";
        case MOTOR_MGR_REJECTED_SPEED_LIMIT:  return "SPEED OVER CONFIG LIMIT\r\n";
        case MOTOR_MGR_REJECTED_CONFIG:       return "INVALID MOTOR CONFIG\r\n";
        case MOTOR_MGR_REJECTED_TARGET:       return "INVALID POSITION TARGET\r\n";
        case MOTOR_MGR_REJECTED_OFFLINE:      return "OFFLINE: NO FRESH HEARTBEAT\r\n";
        case MOTOR_MGR_REJECTED_NODE:         return "NODE NOT CONFIGURED\r\n";
        case MOTOR_MGR_REJECTED_DUPLICATE:    return "DUPLICATE NODE IN GROUP\r\n";
        case MOTOR_MGR_REJECTED_NOT_INIT:     return "MOTOR MANAGER NOT READY\r\n";
        default:                              return "TARGET REJECTED\r\n";
    }
}

/* 位置目标下发的结果。注意"已入队"不等于"已到位"。 */
static void PrintSetPositionResult(uint8_t node_id,
                                   MotorManager_Result result,
                                   float angle_deg)
{
    char text[64];

    switch (result)
    {
        case MOTOR_MGR_ACCEPTED_SENT:
            snprintf(text, sizeof(text),
                     "TARGET SENT=%.2f deg\r\n", (double)angle_deg);
            Motor_Print(node_id, text);
            break;

        /* 队列满时目标根本没发出去，要如实要求重发，不能当成功 */
        case MOTOR_MGR_REJECTED_TX_BUSY:
            Motor_Print(node_id, "TARGET TX QUEUE FULL: RESEND\r\n");
            break;

        case MOTOR_MGR_REJECTED_TX_ERROR:
            Motor_Print(node_id, "POSITION TARGET TX FAIL\r\n");
            break;

        default:
            Motor_Print(node_id, TargetRejectText(result));
            break;
    }
}

/* P的受理结果：受理只表示登记成功，真正就绪看POSITION READY事件 */
static void PrintStartPositionResult(uint8_t node_id,
                                     MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_ACCEPTED:
            Motor_Print(node_id, "POSITION START SCHEDULED\r\n");
            break;
        case MOTOR_MGR_REJECTED_BUSY:
            Motor_Print(node_id, "SEND X BEFORE P\r\n");
            break;
        case MOTOR_MGR_REJECTED_NOT_FRESH_IDLE:
            Motor_Print(node_id, "NEED FRESH IDLE HEARTBEAT\r\n");
            break;
        case MOTOR_MGR_REJECTED_NO_FEEDBACK:
            Motor_Print(node_id, "NO FRESH POSITION\r\n");
            break;
        case MOTOR_MGR_REJECTED_MOVING:
            Motor_Print(node_id, "WAIT MOTOR STOP\r\n");
            break;

        /* 失联时驱动器状态未知，位置模式不能启动 */
        case MOTOR_MGR_REJECTED_OFFLINE:
            Motor_Print(node_id, "OFFLINE: NO FRESH HEARTBEAT\r\n");
            break;

        case MOTOR_MGR_REJECTED_NOT_INIT:
            Motor_Print(node_id, "MOTOR MANAGER NOT READY\r\n");
            break;

        default:
            Motor_Print(node_id, "POSITION REQUEST REJECTED\r\n");
            break;
    }
}

/* S/R的受理结果：运行中调速是同步完成的，其余靠SPEED READY事件 */
static void PrintStartVelocityResult(uint8_t node_id,
                                     MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_ACCEPTED:
            Motor_Print(node_id, "SPEED START SCHEDULED\r\n");
            break;
        case MOTOR_MGR_ACCEPTED_UPDATED:
            Motor_Print(node_id, "MOTOR SPEED UPDATED\r\n");
            break;
        case MOTOR_MGR_REJECTED_POSITION_MODE:
            Motor_Print(node_id, "SEND X BEFORE S/R\r\n");
            break;
        case MOTOR_MGR_REJECTED_BUSY:
            Motor_Print(node_id, "START PENDING: WAIT READY\r\n");
            break;
        case MOTOR_MGR_REJECTED_AXIS_ERROR:
            Motor_Print(node_id, "AXIS ERROR: SEND X FIRST\r\n");
            break;

        /* 超过该电机配置的速度上限：一帧没发，必须说清楚是没执行而不是没生效 */
        case MOTOR_MGR_REJECTED_SPEED_LIMIT:
            Motor_Print(node_id, "SPEED OVER CONFIG LIMIT: NOT SENT\r\n");
            break;

        /* 失联时启停都不允许：驱动器状态未知 */
        case MOTOR_MGR_REJECTED_OFFLINE:
            Motor_Print(node_id, "OFFLINE: NO FRESH HEARTBEAT\r\n");
            break;

        /* 队列满说明新速度没发出去，电机仍按旧速度转，必须说清楚 */
        case MOTOR_MGR_REJECTED_TX_BUSY:
            Motor_Print(node_id, "MOTOR TX QUEUE FULL: RESEND\r\n");
            break;
        case MOTOR_MGR_REJECTED_TX_ERROR:
            Motor_Print(node_id, "MOTOR TX FAIL\r\n");
            break;
        default:
            Motor_Print(node_id, "SPEED REQUEST REJECTED\r\n");
            break;
    }
}

/* Z的受理结果 */
static void PrintSetZeroResult(uint8_t node_id, MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_ACCEPTED:
            Motor_Print(node_id, "ZERO SET\r\n");
            break;
        case MOTOR_MGR_REJECTED_RUNNING:
            Motor_Print(node_id, "SEND X BEFORE Z\r\n");
            break;

        /* 零点必须建立在可信的当前位置上，失联时位置不可信 */
        case MOTOR_MGR_REJECTED_OFFLINE:
            Motor_Print(node_id, "OFFLINE: NO FRESH HEARTBEAT\r\n");
            break;

        case MOTOR_MGR_REJECTED_NO_FEEDBACK:
            Motor_Print(node_id, "NO FRESH POSITION\r\n");
            break;
        case MOTOR_MGR_REJECTED_MOVING:
            Motor_Print(node_id, "WAIT MOTOR STOP\r\n");
            break;
        default:
            Motor_Print(node_id, "ZERO REQUEST REJECTED\r\n");
            break;
    }
}

/* X的受理结果：入队不代表已经停止，确认看IDLE CONFIRMED事件 */
static void PrintStopRequestResult(uint8_t node_id,
                                   MotorManager_Result result)
{
    if (result == MOTOR_MGR_ACCEPTED)
    {
        Motor_Print(node_id, "STOP SCHEDULED\r\n");
    }
    else if (result == MOTOR_MGR_ACCEPTED_ALREADY)
    {
        Motor_Print(node_id, "STOP ALREADY PENDING\r\n");
    }
    else
    {
        /* 管理模块未就绪时才会走到这里。串口路径上MotorTest_Init已经失败过，
         * 正常运行时到不了，但不能因此静默——停止请求被丢弃必须看得见。
         */
        Motor_Print(node_id, TargetRejectText(result));
    }
}

/* ------------------------------------------------------------------
 * 异步事件 -> 提示文字
 *
 * 事件回调由MotorManager_Process在主循环上下文同步调用，
 * 这里只做非阻塞输出，不再回调管理模块的控制接口。
 * ------------------------------------------------------------------ */

/* 启动超时的两个原因分开说：总超时表示整条启动流程被取消（队列一直满、
 * 或步骤之间耗得太久），闭环确认超时则指向驱动器没有进入闭环。
 * 两者的处置不同，混成一句"START TIMEOUT"操作者分不清该查哪里。
 */
static const char *StartTimeoutText(MotorManager_AbortReason reason)
{
    if (reason == MOTOR_MGR_ABORT_TOTAL_TIMEOUT)
        return "START TIMEOUT: OVERALL, CANCELLED, STOPPING\r\n";
    return "START TIMEOUT: CLOSED LOOP NOT CONFIRMED\r\n";
}

static void OnManagerEvent(MotorManager_Event event,
                           const MotorManager_EventInfo *info,
                           void *user)
{
    (void)user;
    uint8_t id = info->node_id;

    switch (event)
    {
        case MOTOR_MGR_EVENT_POSITION_START_ABORTED:
            if (info->abort_reason == MOTOR_MGR_ABORT_HEARTBEAT_OR_ERROR)
                Motor_Print(id, "START ABORTED: HEARTBEAT OR ERROR\r\n");
            else if (info->abort_reason == MOTOR_MGR_ABORT_NOT_IDLE)
                Motor_Print(id, "START ABORTED: NOT IDLE\r\n");
            else if (info->abort_reason == MOTOR_MGR_ABORT_POSITION_NOT_STABLE)
                Motor_Print(id, "START ABORTED: POSITION NOT STABLE\r\n");
            else
                Motor_Print(id, "START ABORTED: INVALID STEP\r\n");
            break;

        case MOTOR_MGR_EVENT_POSITION_START_TIMEOUT:
            Motor_Print(id, StartTimeoutText(info->abort_reason));
            break;

        case MOTOR_MGR_EVENT_POSITION_START_TX_FAIL:
            Motor_Print(id, "START TX FAIL\r\n");
            break;

        case MOTOR_MGR_EVENT_POSITION_READY:
            Motor_Print(id, "POSITION READY\r\n");
            break;

        case MOTOR_MGR_EVENT_SPEED_START_ABORTED:
            if (info->abort_reason == MOTOR_MGR_ABORT_HEARTBEAT_OR_ERROR)
                Motor_Print(id, "SPEED START ABORTED: HEARTBEAT OR ERROR\r\n");
            else
                Motor_Print(id, "SPEED START ABORTED: INVALID STEP\r\n");
            break;

        case MOTOR_MGR_EVENT_SPEED_START_TIMEOUT:
            Motor_Print(id, StartTimeoutText(info->abort_reason));
            break;

        case MOTOR_MGR_EVENT_SPEED_START_TX_FAIL:
            Motor_Print(id, "SPEED START TX FAIL\r\n");
            break;

        case MOTOR_MGR_EVENT_SPEED_READY:
            /* 走到这里才说明驱动器已确认闭环，目标速度也确实发出去了。
             * 这里报的是操作者请求的关节方向——配置方向为-1时，
             * 驱动器收到的其实是相反的符号，所以不能拿报文里的值来提示正反转。
             */
            Motor_Print(id, info->velocity_rev_s >= 0.0f
                        ? "MOTOR FORWARD\r\n" : "MOTOR REVERSE\r\n");
            break;

        case MOTOR_MGR_EVENT_STOP_SCHEDULED:
            Motor_Print(id, "STOP SCHEDULED\r\n");
            break;

        case MOTOR_MGR_EVENT_STOP_ALREADY_PENDING:
            Motor_Print(id, "STOP ALREADY PENDING\r\n");
            break;

        case MOTOR_MGR_EVENT_IDLE_ENQUEUED:
            Motor_Print(id, "IDLE ENQUEUED\r\n");
            break;

        case MOTOR_MGR_EVENT_IDLE_CONFIRMED:
            Motor_Print(id, "IDLE CONFIRMED\r\n");
            break;

        case MOTOR_MGR_EVENT_STOP_UNCONFIRMED:
            Motor_Print(id, "STOP UNCONFIRMED: CHECK CAN, RETRY X\r\n");
            break;

        case MOTOR_MGR_EVENT_STOP_INVALID_STEP:
            Motor_Print(id, "STOP INVALID STEP\r\n");
            break;

        case MOTOR_MGR_EVENT_RUN_RELEASED:
        {
            /* 三种原因都可能是"电机还在动"：失联时状态未知，退出闭环后是在惯性滑行。
             * 所以提示的是要确认它真的停了，而不是让人以为已经安全。
             * 带上最后已知的状态：失联时它是判断"多半还在转"的唯一线索
             * （STATE=8表示最后收到它时还在闭环），省掉再敲一次STATUS。
             * 缓冲留够余量，不能让尾部那句可操作的提示被静默截断。
             */
            const char *reason;
            char text[128];

            if (info->release_reason == MOTOR_MGR_RELEASE_AXIS_ERROR)
                reason = "AXIS ERROR";
            else if (info->release_reason == MOTOR_MGR_RELEASE_HEARTBEAT_LOST)
                reason = "HEARTBEAT LOST";
            else
                reason = "AXIS LEFT CLOSED LOOP";

            snprintf(text, sizeof(text),
                     "RUN RELEASED: %s (LAST STATE=%u); VERIFY MOTOR STOPPED\r\n",
                     reason, (unsigned int)info->last_axis_state);
            Motor_Print(id, text);
            break;
        }

        default:
            break;
    }
}

/* ------------------------------------------------------------------
 * 单电机命令
 * ------------------------------------------------------------------ */

/* X即使离线也允许尝试发送退出闭环；其他操作需有近期心跳。
 * 停止未确认时只允许再次X。这两条都是"要不要跟这台电机说话"的显示策略，
 * 管理模块内部同样会拒绝，这里先挡一次是为了给出更贴切的提示。
 */
static void HandleCommand(uint8_t node_id, uint8_t command)
{
    MotorManager_Status status;

    if (MotorManager_GetStatus(node_id, &status) != MOTOR_MGR_ACCEPTED)
    {
        UART_Print("NODE NOT CONFIGURED\r\n");
        return;
    }

    if (command != 'X' && command != 'x' &&
        (status.stop_pending != 0U || status.stop_failed != 0U))
    {
        Motor_Print(node_id, "STOP NOT CONFIRMED: WAIT OR RETRY X\r\n");
        return;
    }

    if (command != 'X' && command != 'x' && status.online == 0U)
    {
        Motor_Print(node_id, "OFFLINE: NO FRESH HEARTBEAT\r\n");
        return;
    }

    switch (command)
    {
        case 'S': case 's':
            /* 只登记，实际启动由管理模块分步推进 */
            PrintStartVelocityResult(
                node_id, MotorManager_StartVelocity(node_id, TEST_SPEED_REV_S));
            break;
        case 'R': case 'r':
            PrintStartVelocityResult(
                node_id, MotorManager_StartVelocity(node_id, -TEST_SPEED_REV_S));
            break;
        case 'X': case 'x':
            PrintStopRequestResult(node_id, MotorManager_RequestStop(node_id));
            break;
        case 'Z': case 'z':
            PrintSetZeroResult(node_id, MotorManager_SetZero(node_id));
            break;
        case 'P': case 'p':
            PrintStartPositionResult(node_id,
                                     MotorManager_StartPosition(node_id));
            break;
        case '+':
            /* 到软件零点正方向10°，不是增加10° */
            PrintSetPositionResult(node_id,
                                   MotorManager_SetPosition(node_id, 10.0f),
                                   10.0f);
            break;

        case '-':
            /* 到软件零点负方向10° */
            PrintSetPositionResult(node_id,
                                   MotorManager_SetPosition(node_id, -10.0f),
                                   -10.0f);
            break;

        case '0':
            /* 数字0：回到软件零点，并保持位置 */
            PrintSetPositionResult(node_id,
                                   MotorManager_SetPosition(node_id, 0.0f),
                                   0.0f);
            break;
        default:
            Motor_Print(node_id, "UNKNOWN COMMAND\r\n");
            break;
    }
}

/* 输出状态时同时报告心跳在线和位置新鲜度。
 * OFFLINE时的state/error只是上次缓存，不能当作当前状态。
 */
static void PrintStatus(uint8_t node_id)
{
    MotorManager_Status status;
    char text[150];

    if (MotorManager_GetStatus(node_id, &status) != MOTOR_MGR_ACCEPTED)
    {
        UART_Print("NODE NOT CONFIGURED\r\n");
        return;
    }

    if (status.feedback_valid != 0U && isfinite(status.position_rev))
    {
        snprintf(text, sizeof(text),
                 "%s fresh=%u zero=%u ANGLE=%.2f deg pos_raw=%.3f state=%u error=0x%08lX\r\n",
                 status.online != 0U ? "ONLINE" : "OFFLINE",
                 (unsigned int)status.feedback_fresh,
                 (unsigned int)status.zero_valid,
                 (double)status.angle_deg,
                 (double)status.position_rev,
                 (unsigned int)status.axis_state,
                 (unsigned long)status.axis_error);
    }
    else
    {
        snprintf(text, sizeof(text), "%s NO POSITION state=%u error=0x%08lX\r\n",
                 status.online != 0U ? "ONLINE" : "OFFLINE",
                 (unsigned int)status.axis_state,
                 (unsigned long)status.axis_error);
    }
    Motor_Print(node_id, text);
}

/* 只读总线诊断：报告每条总线的收帧情况和FDCAN协议状态。
 * 不发送任何CAN帧，不改变电机状态，只读寄存器。
 *
 * 判读方法：
 *   rx=0 dropped=0 且不在busoff   → 总线上没有帧，查收发器供电和接线
 *   dropped>0                     → 帧在进来，但节点号不是配置值，看unk_id
 *   lasterr=位/填充/CRC错误, rec>0 → 收到乱码，查波特率和接线
 *   tec>=128 或 busoff=1          → 发送没人应答，总线上只有自己
 */
static void PrintCanDiag(void)
{
    char text[160];

    for (uint8_t bus = 0U; bus < MOTOR_MANAGER_BUS_COUNT; bus++)
    {
        MotorManager_BusStatus status;

        if (MotorManager_GetBusStatus(bus, &status) != MOTOR_MGR_ACCEPTED)
        {
            snprintf(text, sizeof(text), "CAN%u STATUS READ FAIL\r\n",
                     (unsigned int)(bus + 1U));
            UART_Print(text);
            continue;
        }

        if (status.started == 0U)
        {
            snprintf(text, sizeof(text), "CAN%u NOT STARTED\r\n",
                     (unsigned int)(bus + 1U));
            UART_Print(text);
            continue;
        }

        if (status.valid == 0U)
        {
            snprintf(text, sizeof(text), "CAN%u STATUS READ FAIL\r\n",
                     (unsigned int)(bus + 1U));
            UART_Print(text);
            continue;
        }

        snprintf(text, sizeof(text),
                 "CAN%u rx=%lu dropped=%lu unk_id=%lu fifo=%lu "
                 "tec=%lu rec=%lu busoff=%lu passive=%lu lasterr=%lu\r\n",
                 (unsigned int)(bus + 1U),
                 (unsigned long)status.rx_count,
                 (unsigned long)status.rx_dropped,
                 (unsigned long)status.last_unknown_id,
                 (unsigned long)status.rx_fifo_fill,
                 (unsigned long)status.tx_error_count,
                 (unsigned long)status.rx_error_count,
                 (unsigned long)status.bus_off,
                 (unsigned long)status.error_passive,
                 (unsigned long)status.last_error_code);
        UART_Print(text);
    }
}

/* ------------------------------------------------------------------
 * 文本解析
 * ------------------------------------------------------------------ */

/* 解析ID后将cursor移动到剩余参数；完整检查防止误选电机。 */
static uint8_t ParseNodeId(char **cursor, uint8_t *node_id)
{
    char *end;
    errno = 0;
    long id = strtol(*cursor, &end, 10);
    if (end == *cursor || errno != 0 || id < 0 || id > 63 ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        UART_Print("INVALID NODE ID\r\n");
        return 0U;
    }
    while (isspace((unsigned char)*end)) end++;
    *cursor = end;

    if (MotorManager_IsNodeConfigured((uint8_t)id) == 0U)
    {
        UART_Print("NODE NOT CONFIGURED\r\n");
        return 0U;
    }

    *node_id = (uint8_t)id;
    return 1U;
}

/* GROUP采用两个阶段：
 * 本层只负责把文本解析成结构化的目标数组，
 * 整组检查与发送由管理模块完成，保证"全检查通过才发送"。
 */
static void HandleGroup(char *args)
{
    /* 一条指令中，每台电机最多出现一次 */
    MotorManager_GroupTarget targets[MOTOR_MANAGER_MAX_NODES];
    uint8_t count = 0U;
    char *cursor = args;

    /* 第一部分：解析ID:角度 */
    while (1)
    {
        while (isspace((unsigned char)*cursor)) cursor++;
        if (*cursor == '\0') break;

        if (count >= MotorManager_GetNodeCount())
        {
            UART_Print("GROUP TOO MANY TARGETS\r\n");
            return;
        }

        char *end;

        errno = 0;
        long id = strtol(cursor, &end, 10);

        /* ID后必须紧跟冒号，例如8:5 */
        if (end == cursor || errno != 0 ||
            id < 0 || id > 63 || *end != ':')
        {
            UART_Print("FORMAT: GROUP 8:5 1:-5\r\n");
            return;
        }

        cursor = end + 1; /* 跳过冒号，开始读取角度 */

        errno = 0;
        float angle = strtof(cursor, &end);

        /* 一个角度结束后，只允许空白或整行结束 */
        if (end == cursor || errno != 0 || !isfinite(angle) ||
            (*end != '\0' && !isspace((unsigned char)*end)))
        {
            UART_Print("GROUP INVALID ANGLE\r\n");
            return;
        }

        if (MotorManager_IsNodeConfigured((uint8_t)id) == 0U)
        {
            UART_Print("GROUP NODE NOT CONFIGURED\r\n");
            return;
        }

        /* 拒绝同一节点出现两次，避免目标含义不明确。
         * 这里只是尽早给出更明确的提示，真正保证"整组拒绝、一帧不发"的
         * 是MotorManager_SetGroupPositions里的重复检查——那层才是权威，
         * 直接调用管理层的调用方不会经过这里。
         */
        for (uint8_t i = 0U; i < count; i++)
        {
            if (targets[i].node_id == (uint8_t)id)
            {
                Motor_Print((uint8_t)id, "GROUP DUPLICATE NODE\r\n");
                return;
            }
        }

        targets[count].node_id = (uint8_t)id;
        targets[count].angle_deg = angle;
        count++;
        cursor = end;
    }

    if (count == 0U)
    {
        UART_Print("FORMAT: GROUP 8:5 1:-5\r\n");
        return;
    }

    /* 第二部分：整组检查通过后才依次发送。
     * 目标可能分布在不同总线上，管理模块按各电机自己的句柄发送。
     * CAN发送不是原子操作：中途失败时，之前的帧无法撤回。
     * 发送过程中不打印成功信息，减少两帧之间的串口延时。
     */
    MotorManager_Result fail_reason;
    uint8_t fail_index = 0U;
    uint8_t sent = 0U;

    MotorManager_GroupOutcome outcome = MotorManager_SetGroupPositions(
        targets, count, &fail_reason, &fail_index, &sent);

    if (outcome == MOTOR_MGR_GROUP_REJECTED)
    {
        /* 先说明是哪台、为什么，再说整组没发 */
        Motor_Print(targets[fail_index].node_id, TargetRejectText(fail_reason));
        UART_Print("GROUP REJECTED: NO TARGET SENT\r\n");
        return;
    }

    char text[80];

    if (outcome == MOTOR_MGR_GROUP_PARTIAL)
    {
        /* 队列满只是暂时发不出去，和真错误分开报告 */
        Motor_Print(targets[fail_index].node_id,
                    fail_reason == MOTOR_MGR_REJECTED_TX_BUSY
                    ? "GROUP TX QUEUE FULL\r\n"
                    : "GROUP TARGET TX FAIL\r\n");
    }

    snprintf(text, sizeof(text),
             "GROUP ENQUEUED=%u/%u\r\n",
             (unsigned int)sent, (unsigned int)count);
    UART_Print(text);

    if (sent != count)
    {
        UART_Print("GROUP INCOMPLETE: CHECK MOTORS; STOP ALL IF NEEDED\r\n");
    }
}

/* 发送压力测试：不检查在线、反馈和电机状态，只压CAN发送队列这一层。
 * 它按主循环的速度连续发帧，直到count帧全部入队为止，用来复现
 * "连发速度快过总线排空速度"这个真实场景——发送FIFO只有3格，
 * 而本工程总线为1Mbps，发一帧要100微秒以上，
 * 所以8台电机的GROUP目标必然撞上队列满。
 *
 * 发送的是0字节的清错误帧：不改变轴状态，也不会让电机转动，
 * 但会清掉驱动器上锁存的错误，要排查错误就先看STATUS再跑本命令。
 * 任何一台电机的停止还没确认时，本测试立即让路。
 */
#define BURST_MAX_FRAMES  64U
#define BURST_TIMEOUT_MS  1000U

static struct
{
    uint8_t node_id;
    uint8_t active;
    uint8_t remaining;     /* 还剩几帧没入队 */
    uint8_t retry_pending; /* 当前这帧被队列满挡回过 */
    uint16_t frames;       /* 已经入队的帧数 */
    uint16_t retries;      /* 因队列满重试的轮数，不是丢失的帧数 */
    uint16_t error;
    uint32_t begin_tick;
} burst;

static void HandleBurst(char *args)
{
    char *end;
    errno = 0;
    long id = strtol(args, &end, 10);
    if (end == args || errno != 0 || id < 0 || id > 63 ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        UART_Print("FORMAT: BURST <ID> <COUNT>\r\n");
        return;
    }
    while (isspace((unsigned char)*end)) end++;

    char *cursor = end;
    errno = 0;
    long count = strtol(cursor, &end, 10);
    if (end == cursor || errno != 0 ||
        count < 1 || count > (long)BURST_MAX_FRAMES ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        UART_Print("BURST COUNT 1..64\r\n");
        return;
    }

    if (MotorManager_IsNodeConfigured((uint8_t)id) == 0U)
    {
        UART_Print("NODE NOT CONFIGURED\r\n");
        return;
    }

    if (burst.active != 0U)
    {
        UART_Print("BURST ALREADY RUNNING\r\n");
        return;
    }

    burst.node_id = (uint8_t)id;
    burst.remaining = (uint8_t)count;
    burst.retry_pending = 0U;
    burst.frames = 0U;
    burst.retries = 0U;
    burst.error = 0U;
    burst.begin_tick = HAL_GetTick();
    burst.active = 1U;

    UART_Print("BURST STARTED: RESULTS REPORTED WHEN COMPLETE\r\n");
}

static void ProcessBurst(void)
{
    if (burst.active == 0U) return;

    /* 停止优先：任何一台电机还有停止没确认，诊断流量必须让路，
     * 否则它会一直占着发送队列，干扰IDLE帧的排空和确认。
     */
    if (MotorManager_AnyStopPending() != 0U)
    {
        burst.active = 0U;
        UART_Print("\r\nBURST CANCELLED BY STOP\r\n");
        return;
    }

    /* 兜底：队列真的排不空时不能无限占着重试，主循环还要干别的 */
    if ((uint32_t)(HAL_GetTick() - burst.begin_tick) >= BURST_TIMEOUT_MS)
    {
        burst.active = 0U;
        UART_Print("\r\nBURST TIMEOUT: TX QUEUE STUCK\r\n");
        return;
    }

    HAL_StatusTypeDef status = MotorManager_DiagClearErrors(burst.node_id);

    if (status == HAL_BUSY)
    {
        /* 队列满：这一帧没进去，下一轮主循环接着试，不丢帧。
         * 每轮都打印会刷屏，所以只记次数，等真正入队时打一个r。
         */
        burst.retries++;
        burst.retry_pending = 1U;
        return;
    }

    if (status != HAL_OK)
    {
        burst.error++;
        /* 不逐字符打印，结束后一次输出完整统计行，避免溢出时残留半行。 */
    }
    else
    {
        burst.retry_pending = 0U;
        burst.frames++;
    }

    if (--burst.remaining == 0U)
    {
        burst.active = 0U;
        char text[80];
        snprintf(text, sizeof(text),
                 "BURST frames=%u retries=%u err=%u\r\n",
                 (unsigned int)burst.frames,
                 (unsigned int)burst.retries,
                 (unsigned int)burst.error);
        UART_Print(text);
    }
}

/* ------------------------------------------------------------------
 * 整行命令
 * ------------------------------------------------------------------ */

/* 支持POS 1 5、P 1、Z 1、X 1等；单字符指令始终控制默认节点8。
 * STATUS 1 / STATUS ALL用于查询，不会使电机运动。
 * BURST <ID> <COUNT>是发送队列诊断，绕过所有状态检查连续发帧，
 * 队列满就重试，直到COUNT帧全部入队。
 */
static void HandleLine(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    size_t length = strlen(line);
    while (length > 0U && isspace((unsigned char)line[length - 1U]))
        line[--length] = '\0';
    if (length == 0U) return;

    char *args = line;
    while (*args != '\0' && !isspace((unsigned char)*args)) args++;
    if (*args != '\0') *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

    /* 全部退出闭环：遍历配置表逐台请求停止，不把节点编号写死，
     * 后续增加电机表项后自动覆盖新节点。
     */
    if (strcmp(line, "STOP") == 0 && strcmp(args, "ALL") == 0)
    {
        for (uint8_t i = 0U; i < MotorManager_GetNodeCount(); i++)
        {
            uint8_t node_id = MotorManager_GetNodeId(i);

            /* 某台受理失败也继续尝试其余电机 */
            PrintStopRequestResult(node_id,
                                   MotorManager_RequestStop(node_id));
        }

        /* 发送入队不代表已经停止，真实状态仍需查看心跳 */
        UART_Print("CHECK STATUS ALL FOR IDLE\r\n");
        return;
    }
    if (strcmp(line, "STATUS") == 0 && strcmp(args, "ALL") == 0)
    {
        for (uint8_t i = 0U; i < MotorManager_GetNodeCount(); i++)
        {
            PrintStatus(MotorManager_GetNodeId(i));
        }
        return;
    }
    /* 总线诊断：只读，不带参数 */
    if (strcmp(line, "CAN") == 0 && *args == '\0')
    {
        PrintCanDiag();
        return;
    }
    /* 发送队列诊断：会往总线发帧，但只是清错误帧，不改变电机状态 */
    if (strcmp(line, "BURST") == 0)
    {
        HandleBurst(args);
        return;
    }
    /* 此时line是命令名，args是后面的参数文字 */
    if (strcmp(line, "GROUP") == 0)
    {
        HandleGroup(args);
        return;
    }
    uint8_t is_pos = strcmp(line, "POS") == 0;
    uint8_t is_status = strcmp(line, "STATUS") == 0;
    uint8_t is_single = strlen(line) == 1U && strchr("SsRrXxZzPp+-0", line[0]) != NULL;
    if (!is_pos && !is_status && !is_single)
    {
        UART_Print("UNKNOWN COMMAND\r\n");
        return;
    }

    /* 单字符指令固定操作默认节点，带ID的命令操作指定节点，不使用隐式选中状态 */
    uint8_t node_id = DEFAULT_NODE_ID;
    if (is_single && *args == '\0')
    {
        if (MotorManager_IsNodeConfigured(node_id) == 0U) return;
    }
    else if (ParseNodeId(&args, &node_id) == 0U)
    {
        return;
    }

    if (is_pos)
    {
        char *end;
        errno = 0;
        float angle = strtof(args, &end);
        if (end == args || errno != 0 || !isfinite(angle))
        {
            Motor_Print(node_id, "INVALID ANGLE\r\n");
            return;
        }
        while (isspace((unsigned char)*end)) end++;
        if (*end != '\0')
        {
            UART_Print("FORMAT: POS <ID> <ANGLE>\r\n");
            return;
        }
        PrintSetPositionResult(node_id,
                               MotorManager_SetPosition(node_id, angle),
                               angle);
    }
    else if (*args != '\0') UART_Print("UNEXPECTED ARGUMENT\r\n");
    else if (is_status) PrintStatus(node_id);
    else HandleCommand(node_id, (uint8_t)line[0]);
}

/* 接收字符，遇到回车或换行才执行整行命令 */
static void ProcessUartByte(uint8_t byte)
{
    if (byte == '\r' || byte == '\n')
    {
        if (uart_line_overflow != 0U)
        {
            UART_Print("COMMAND TOO LONG\r\n");
        }
        else if (uart_line_lost != 0U)
        {
            UART_Print("RX OVERFLOW: INPUT DROPPED, RESEND COMMANDS\r\n");
        }
        else if (uart_line_length > 0U)
        {
            /* C语言字符串必须以'\0'结束 */
            uart_line[uart_line_length] = '\0';
            HandleLine(uart_line);
        }

        /* 为下一行命令重新准备缓冲区 */
        uart_line_length = 0U;
        uart_line_overflow = 0U;
        uart_line_lost = 0U;
        return;
    }

    /* 本行已经作废，后续字符一直丢弃到换行 */
    if (uart_line_overflow != 0U || uart_line_lost != 0U)
    {
        return;
    }

    /* 留一个字节给字符串结束符'\0' */
    if (uart_line_length >= sizeof(uart_line) - 1U)
    {
        uart_line_overflow = 1U;
        return;
    }

    uart_line[uart_line_length++] = (char)byte;
}

/* ------------------------------------------------------------------
 * 初始化失败的诊断
 * ------------------------------------------------------------------ */

/* 配置错误的措辞。管理模块只回类型和下标，这里负责翻译成人能读的文字。 */
static const char *InitErrorText(MotorConfig_Error error)
{
    switch (error)
    {
        case MOTOR_CONFIG_ERR_NULL:      return "CONFIG TABLE IS NULL";
        case MOTOR_CONFIG_ERR_COUNT:     return "NODE COUNT OUT OF 1..8";
        case MOTOR_CONFIG_ERR_NODE_ID:   return "NODE ID OUT OF RANGE";
        case MOTOR_CONFIG_ERR_NODE_DUP:  return "DUPLICATE NODE ID";
        case MOTOR_CONFIG_ERR_BUS:       return "INVALID CAN BUS INDEX";
        case MOTOR_CONFIG_ERR_GEAR:      return "GEAR RATIO NOT FINITE POSITIVE";
        case MOTOR_CONFIG_ERR_DIRECTION: return "DIRECTION NOT +1 OR -1";
        case MOTOR_CONFIG_ERR_ANGLE:     return "ANGLE LIMITS INVALID";
        case MOTOR_CONFIG_ERR_VELOCITY:  return "SPEED LIMIT NOT FINITE POSITIVE";
        default:                         return "UNKNOWN CONFIG ERROR";
    }
}

/* 打印初始化失败的结构化诊断，并在返回前把队列发出去。
 *
 * 为什么这里要等：main在MotorTest_Init返回HAL_ERROR后会进Error_Handler，
 * 那里第一件事是__disable_irq，而本工程的串口发送完全由中断驱动，
 * 中断一关，刚排进队列的字节就永远发不出来了——诊断等于没打。
 * 所以只能在这里有限度地等发送排空。这是条致命路径，卡住的时间换的是
 * 一条能看清原因的报错；200ms对115200下的几十字节绰绰有余。
 */
static void PrintInitError(void)
{
    MotorConfig_Error error = MOTOR_CONFIG_OK;
    uint8_t index = 0U;
    char text[128];

    if (MotorManager_GetInitError(&error, &index) == 0U)
    {
        /* 未就绪但不是配置问题：两条总线里至少有一条没启动成功 */
        UART_Print("MOTOR INIT FAIL: CONFIG OK, CAN START FAILED\r\n");
    }
    else
    {
        snprintf(text, sizeof(text),
                 "MOTOR INIT FAIL: %s (CONFIG INDEX %u)\r\n",
                 InitErrorText(error), (unsigned int)index);
        UART_Print(text);
    }

    UART_Print("MOTOR MANAGER NOT READY: NO CAN, NO MOTION\r\n");

    for (uint32_t i = 0U; i < 200U; i++)
    {
        BSP_UART_TxTick();
        HAL_Delay(1U);
    }
}

HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can1,
                                 FDCAN_HandleTypeDef *can2,
                                 UART_HandleTypeDef *uart)
{
    if (can1 == NULL || can2 == NULL || uart == NULL) return HAL_ERROR;

    /* 先清空就绪标记：初始化成功前MotorTest_Process不运行 */
    test_uart = NULL;

    /* 电机配置表、状态机和CAN收发全部交给管理模块。
     * 失败原因先留着——要等串口起来才能打印，这里不能立刻返回。
     */
    HAL_StatusTypeDef manager_status = MotorManager_Init(can1, can2);
    MotorManager_SetEventCallback(OnManagerEvent, NULL);

    test_uart = uart;

    /* 在打印提示之前就打开中断接收：
     * 下面几行横幅是阻塞发送，期间到达的指令也必须能进缓冲区。
     * 启动失败说明串口不会再收到数据，不能在初始化阶段被忽略。
     */
    if (BSP_UART_Start(uart) != HAL_OK) return HAL_ERROR;

    uart_line_length = 0U;
    uart_line_overflow = 0U;
    uart_line_lost = 0U;
    print_index = 0U;
    print_tick = 0U;

    /* 编译时间由编译器填，开机第一行就能确认板上跑的是哪一版，
     * 省掉"改了没生效"和"根本没烧进去"混在一起查。
     */
    UART_Print("BUILD " __DATE__ " " __TIME__ "\r\n");

    /* 管理模块没起来：先打出结构化诊断再失败。
     * 诊断文字留在本层，管理模块只回错误类型和配置项下标。
     */
    if (manager_status != HAL_OK)
    {
        PrintInitError();
        return HAL_ERROR;
    }

    UART_Print("CAN LISTENING\r\n");
    UART_Print(
    "COMMANDS: S=FORWARD R=REVERSE X=IDLE Z=ZERO P=HOLD "
    "+=10deg -=-10deg 0=ZERO TARGET (DEFAULT ID=8)\r\n");
    UART_Print("NODES: 8=FDCAN1 1=FDCAN2; P/Z/X/S/R <ID>; POS <ID> <DEG>; STATUS <ID>/ALL\r\n");
    UART_Print("STOP ALL = REQUEST IDLE FOR ALL CONFIGURED MOTORS\r\n");
    UART_Print("GROUP EXAMPLE: GROUP 8:5 1:-5\r\n");
    UART_Print("CAN = BUS DIAGNOSTICS (READ ONLY)\r\n");
    UART_Print("BURST <ID> <COUNT> = TX QUEUE TEST (1..64, NO STATE CHECKS)\r\n");
    return HAL_OK;
}

void MotorTest_Process(void)
{
    /* 管理模块和串口都就绪之后才允许运行 */
    if (test_uart == NULL) return;

    /* 把上一轮没发完的内容推出去，并补发TX溢出提示。
     * 发送本身在中断里进行，这里只是防止没人接力时队列停住。
     */
    BSP_UART_TxTick();

    /* 先处理反馈，尽量用最新状态检查串口命令 */
    MotorManager_Process();

    /* 字节由串口中断搬进板级缓冲区，这里只负责取走。
     * 溢出说明中间有字节被丢，而且丢的是最新到达的那一段：
     * 缓冲区里已排队的行是完好的，真正被截断的是最后那半行，
     * 它会和下一条命令粘成一条——只丢"下一个换行符前的内容"救不了它。
     * 所以整块作废，从下一个换行符重新开始。
     */
    if (BSP_UART_TakeOverflow() != 0U)
    {
        BSP_UART_Flush();
        uart_line_length = 0U;
        uart_line_lost = 1U;
    }

    /* 每次最多取32字节：整屏粘贴时也要让出主循环去收CAN反馈 */
    for (uint8_t i = 0U; i < 32U; i++)
    {
        uint8_t byte;
        if (BSP_UART_Read(&byte) == 0U) break;
        ProcessUartByte(byte);
    }

    /* 再收一次反馈：命令刚处理完，尽早把新到的心跳和位置拿进来 */
    MotorManager_Process();

    /* 心跳活动指示：一个主循环周期内收到多个心跳只翻转一次 */
    if (MotorManager_TakeHeartbeatActivity() != 0U)
    {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }

    /* 诊断用的发送压力测试：独立于电机状态机，按自己的节奏推进 */
    ProcessBurst();

    /* 每秒只打印一台，轮流输出，避免节点增加后刷屏。
     * 两节点时每台每2秒显示一次；状态更新仍持续进行。
     */
    if ((uint32_t)(HAL_GetTick() - print_tick) >= PRINT_PERIOD_MS)
    {
        uint8_t count = MotorManager_GetNodeCount();

        print_tick = HAL_GetTick();
        PrintStatus(MotorManager_GetNodeId(print_index));
        print_index = (uint8_t)((print_index + 1U) % count);
    }
}
