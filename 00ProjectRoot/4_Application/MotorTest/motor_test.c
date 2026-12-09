#include "motor_test.h"
#include "force6d.h"
#include "ring_force.h"
#include "spring_displacement.h"
#if defined(BENCH_LCD_ENABLED)
#include "bsp_lcd.h"
#endif
#include "motor_manager.h"
#include "motion_observer.h"
#include "imu_demo.h" /* IMU演示：只读，不产生任何电机命令 */
#include "imu_follow.h" /* 单关节位置跟随：只走位置环，不碰FF/TQ */
#include "m2006_app.h" /* CAN1的C610 ID4替代STW节点4 */
#include "m2006.h" /* 设备列表复用M2006实际速度上限 */
#include "bsp_uart.h" /* 串口字节由板级中断缓冲区提供 */
#include "bsp_key.h"  /* 板载按键：急停的触发源。管理层不认识它 */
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

/* CANRAW：采集CAN1三秒，按完整ID汇总，最多保留32个不同ID。
 * 不逐帧打印：电机反馈频繁，逐帧打印会淹没IMU并占满串口。
 * 每个ID保留最后一帧和累计数量；结束后每100ms只打印一条。
 * 所有操作在主循环中完成，没有新增FIFO读取者或CAN发送。 */
#define CAN_RAW_IDS 32U
#define CAN_RAW_WINDOW_MS 3000U
static struct
{
    uint8_t phase; /* 0=关闭，1=采集，2=输出 */
    uint8_t used;
    uint8_t printed;
    uint32_t start_tick;
    uint32_t print_tick;
    uint32_t total;
    uint32_t untracked;
    struct
    {
        BSP_CAN_Frame frame;
        uint32_t count;
        uint32_t last_ms;
    } rows[CAN_RAW_IDS];
} can_raw;

static void CaptureCanRaw(uint8_t bus, const BSP_CAN_Frame *frame, void *user)
{
    (void)user;
    if (bus != 0U || can_raw.phase != 1U) return;
    uint32_t elapsed = (uint32_t)(HAL_GetTick() - can_raw.start_tick);
    if (elapsed >= CAN_RAW_WINDOW_MS) return;
    can_raw.total++;
    uint8_t index;
    for (index = 0U; index < can_raw.used; index++)
        if (can_raw.rows[index].frame.id == frame->id) break;
    if (index == can_raw.used)
    {
        if (can_raw.used >= CAN_RAW_IDS)
        {
            can_raw.untracked++; /* 表已满时未记录的帧数，不能冒充完整抓包 */
            return;
        }
        can_raw.used++;
    }
    can_raw.rows[index].frame = *frame;
    can_raw.rows[index].count++;
    can_raw.rows[index].last_ms = elapsed;
}

static void HandleCanRaw(const char *args)
{
    if (strcmp(args, "OFF") == 0)
    {
        can_raw.phase = 0U;
        UART_Print("CANRAW OFF\r\n");
        return;
    }
    if (*args != '\0')
    {
        UART_Print("FORMAT: CANRAW / CANRAW OFF\r\n");
        return;
    }
    if (can_raw.phase != 0U)
    {
        UART_Print("CANRAW BUSY: WAIT OR SEND CANRAW OFF\r\n");
        return;
    }
    memset(&can_raw, 0, sizeof(can_raw));
    can_raw.start_tick = HAL_GetTick();
    can_raw.phase = 1U;
    UART_Print("CANRAW CAN1: CAPTURE 3000ms, STANDARD CLASSIC DATA ONLY; READ ONLY\r\n");
}

static void ProcessCanRaw(void)
{
    uint32_t now = HAL_GetTick();
    char text[160];
    if (can_raw.phase == 1U &&
        (uint32_t)(now - can_raw.start_tick) >= CAN_RAW_WINDOW_MS)
    {
        can_raw.phase = 2U;
        can_raw.print_tick = now;
        snprintf(text, sizeof(text),
                 "CANRAW SUMMARY CAN1 window=3000ms frames=%lu ids=%u untracked=%lu\r\n",
                 (unsigned long)can_raw.total, (unsigned int)can_raw.used,
                 (unsigned long)can_raw.untracked);
        UART_Print(text);
    }
    if (can_raw.phase != 2U ||
        (uint32_t)(now - can_raw.print_tick) < 100U) return;
    can_raw.print_tick = now;
    if (can_raw.printed >= can_raw.used)
    {
        can_raw.phase = 0U;
        UART_Print("CANRAW DONE (data=LAST FRAME PER ID; count=ALL FRAMES FOR ID)\r\n");
        return;
    }
    uint8_t i = can_raw.printed++;
    const BSP_CAN_Frame *frame = &can_raw.rows[i].frame;
    snprintf(text, sizeof(text),
             "CANRAW CAN1 id=0x%03lX len=%u count=%lu last_ms=%lu data=",
             (unsigned long)frame->id, (unsigned int)frame->length,
             (unsigned long)can_raw.rows[i].count,
             (unsigned long)can_raw.rows[i].last_ms);
    size_t used = strlen(text);
    for (uint8_t n = 0U; n < frame->length && n < 8U; n++)
    {
        /* 固定8字节上限，160字节足够容纳完整行。 */
        int added = snprintf(text + used, sizeof(text) - used, "%02X ",
                             (unsigned int)frame->data[n]);
        if (added < 0 || (size_t)added >= sizeof(text) - used) break;
        used += (size_t)added;
    }
    (void)snprintf(text + used, sizeof(text) - used, "\r\n");
    UART_Print(text);
}

/* 指令回复加节点前缀，便于区分是哪台电机的结果。 */
static void Motor_Print(uint8_t node_id, const char *message)
{
    char text[224];
    snprintf(text, sizeof(text), "ID=%u %s",
             (unsigned int)node_id, message);
    UART_Print(text);
}

/* ------------------------------------------------------------------
 * IMU位置跟随的接线
 *
 * 跟随算法本身全在ImuFollow里，本层只做两件它做不到的事：
 *   1. 把IMU演示层的只读快照翻译成它认识的姿态结构；
 *   2. 把它的输出接到串口，并在命令入口做冲突仲裁（见BlockIfFollowing）。
 *
 * 为什么用provider而不是让它直接调IMU_Demo_GetSnapshot：模拟输入必须能
 * 只进测试构建。真实固件接的是这个函数，测试构建接的是自己造的假姿态流，
 * 跟随模块本身一个字都不用改，也就**没有任何测试专用的代码进到固件里**。
 *
 * 这个函数必须是只读且非阻塞的：它在主循环里被调用。
 * IMU_Demo_GetSnapshot内部不读FIFO、不刷时间戳，符合这个要求。
 * ------------------------------------------------------------------ */

static uint8_t FollowAttitudeSource(ImuFollow_Attitude *out, void *user)
{
    (void)user;

    IMU_Demo_Snapshot snap;

    if (IMU_Demo_GetSnapshot(&snap) == 0U) return 0U;

    /* 注意这里**没有**把"IMU整体ONLINE"当成姿态可用：
     * 加速度和角速度还在更新的时候欧拉角完全可能已经停了，
     * 那时ONLINE仍然成立，而拿来的是一份不动的姿态。
     * 所以only euler_* 这几个字段被用作新鲜度依据，
     * online只作为一个附带信息放进去。
     */
    out->attached = snap.registered;
    out->received = snap.euler_received;
    out->fresh    = snap.euler_fresh;
    out->age_ms   = snap.euler_age_ms;
    out->seq      = snap.euler_seq;
    out->frames   = snap.euler_frames;
    out->roll_deg  = snap.roll_deg;
    out->pitch_deg = snap.pitch_deg;
    out->yaw_deg   = snap.yaw_deg;

    return 1U;
}

static void FollowOutput(const char *text)
{
    UART_Print(text);
}

/* 跟随时这台电机被跟随占用，其它命令一律先拒绝。
 *
 * 为什么要挡：跟随每20ms下发一次目标，此时再插一条POS/P/Z进去，
 * 两者会互相覆盖——电机在下一个控制周期就被跟随拽回去，操作者看到的是
 * "命令发了但没反应"，而真正该做的是先FOLLOW OFF。
 * Z更严重：重设零点会让跟随已经捕获的电机参考位置失去意义。
 *
 * X不在拒绝之列：停止本来就该能随时打断跟随，走的是另一条路
 * （先取消跟随，再照常请求停止），见HandleCommand里的分支。
 *
 * 返回1表示已经拒绝并打印，调用方直接返回。
 */
static uint8_t BlockIfFollowing(uint8_t node_id, const char *what)
{
    if (ImuFollow_ControlledNode() != node_id) return 0U;

    char text[112];
    snprintf(text, sizeof(text),
             "FOLLOWING: %s REJECTED, SEND FOLLOW OFF FIRST\r\n", what);
    Motor_Print(node_id, text);
    return 1U;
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
        case MOTOR_MGR_REJECTED_ESTOP:        return "EMERGENCY STOP: SEND ESTOP CLEAR\r\n";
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
        case MOTOR_MGR_REJECTED_GROUP_BUSY:   return "PREVIOUS GROUP STILL SENDING\r\n";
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

        /* 急停期间不只是"这次没受理"，是"在解除之前都不会受理"，
         * 所以提示里直接给出下一步动作，而不是让人去猜该等还是该重发。
         */
        case MOTOR_MGR_REJECTED_ESTOP:
            Motor_Print(node_id, "EMERGENCY STOP: SEND ESTOP CLEAR\r\n");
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

        /* 速度模式也要先有零点：没有零点就没有可信角度，越限保护是瞎的。
         * 提示里直接给出下一步动作，否则操作者只会看到"被拒绝"。
         */
        case MOTOR_MGR_REJECTED_NO_ZERO:
            Motor_Print(node_id, "NO ZERO: SEND Z FIRST\r\n");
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

        /* 急停期间不许置零：那一刻的"当前位置"多半是应急处置的产物，
         * 不该被记成工作零点。解除之后重新按Z是明确的动作。
         */
        case MOTOR_MGR_REJECTED_ESTOP:
            Motor_Print(node_id, "EMERGENCY STOP: SEND ESTOP CLEAR\r\n");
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

/* 角度文本。保护事件带的可能是NAN——触发时算不出可信角度（没反馈、
 * 位置不是有限数、减速比非法）。直接%f会打印出"nan"或"-nan"，
 * 看起来像个数值；这里换成n/a，和STATUS里"NO POSITION"是一个意思。
 * 缓冲由调用方给：本层没有跨调用保存的东西，不留隐藏状态。
 */
static const char *AngleText(float angle_deg, char *buf, size_t len)
{
    if (!isfinite(angle_deg))
    {
        snprintf(buf, len, "n/a");
    }
    else
    {
        snprintf(buf, len, "%.2f deg", (double)angle_deg);
    }
    return buf;
}

/* 力矩接口的拒绝原因。共用的那几条直接复用TargetRejectText，
 * 只在这里补上力矩特有的那几条，避免两份文案慢慢对不上。
 */
static const char *TorqueRejectText(MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_REJECTED_PROBE_RANGE:
            return "TORQUE/TIME/CURRENT OUT OF PROBE RANGE\r\n";
        case MOTOR_MGR_REJECTED_NO_HOLD:
            return "NO HOLD POINT: SEND P AGAIN\r\n";
        case MOTOR_MGR_REJECTED_TX_BUSY:
            return "TORQUE TX QUEUE FULL: RESEND\r\n";
        case MOTOR_MGR_REJECTED_TX_ERROR:
            return "TORQUE TX FAIL\r\n";
        default:
            return TargetRejectText(result);
    }
}

/* 力矩撤下的原因。这是力矩实验主要要看的东西：
 * "它自己到期了"和"它撞到限位被撤了"是两条完全不同的结论。
 */
static const char *TorqueEndText(uint8_t reason)
{
    switch ((MotorManager_TorqueEndReason)reason)
    {
        case MOTOR_MGR_TORQUE_END_EXPIRED:
            return "EXPIRED";
        case MOTOR_MGR_TORQUE_END_REQUESTED:
            return "CLEARED BY HOST";
        case MOTOR_MGR_TORQUE_END_STOPPED:
            return "STOPPED";
        case MOTOR_MGR_TORQUE_END_ANGLE_LIMIT:
            return "ANGLE LIMIT";
        case MOTOR_MGR_TORQUE_END_VEL_LIMIT:
            return "SPEED LIMIT";
        case MOTOR_MGR_TORQUE_END_FEEDBACK_LOST:
            return "FEEDBACK LOST";
        case MOTOR_MGR_TORQUE_END_OFFLINE:
            return "NODE OFFLINE";
        case MOTOR_MGR_TORQUE_END_AXIS_ERROR:
            return "AXIS ERROR";
        case MOTOR_MGR_TORQUE_END_LEFT_CLOSED_LOOP:
            return "LEFT CLOSED LOOP";
        case MOTOR_MGR_TORQUE_END_ABORTED:
            return "ENTRY ABORTED: NEVER APPLIED";
        default:
            return "UNKNOWN";
    }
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

        /* 两道自动保护。事件本身只说"为什么停"，紧接着还会来一条
         * STOP SCHEDULED，而停没停成仍然只看 IDLE CONFIRMED——
         * 所以这里措辞上不能写成"已停止"。
         */
        case MOTOR_MGR_EVENT_SPEED_LIMIT_TRIPPED:
        {
            char angle[24];
            char text[128];

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "SPEED LIMIT: ANGLE %s; AUTO STOP SCHEDULED\r\n", angle);
            Motor_Print(id, text);
            break;
        }

        case MOTOR_MGR_EVENT_HOST_LOST:
        {
            char angle[24];
            char text[128];

            /* 先转告跟随层，再打印。
             *
             * 顺序在这里是有意义的：失联会让管理层给每台登记停止，
             * 跟随下一拍也会因为"停止中"自己退出——但那样报出来的原因是
             * "STOP PENDING"，看着像是有人按了停止，和"主机没了"要做的事
             * 完全不同（后者要查上位机/网线）。转告一次，跟随就能把
             * HOST LOST这个原因先锁存下来。
             */
            ImuFollow_NotifyHostLost();

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "HOST LINK LOST: AUTO STOP SCHEDULED; ANGLE %s\r\n", angle);
            Motor_Print(id, text);
            break;
        }

        /* 急停是全局事件，不带节点号（管理层送的是INVALID_NODE），
         * 所以这里用UART_Print而不是Motor_Print——后者会打出一个"ID=255"的前缀，
         * 读起来像是某台编号255的电机出事了。
         *
         * 措辞只说"已锁存、已登记停止"，不说"已停机"：真正停没停
         * 由随后每台的IDLE_CONFIRMED回答，和另两道保护一个口径。
         */
        case MOTOR_MGR_EVENT_EMERGENCY_STOP:
            UART_Print("EMERGENCY STOP LATCHED: STOP REQUESTED FOR ALL; "
                       "SEND ESTOP CLEAR TO RESUME\r\n");
            break;

        /* 到位跟踪。三条都只描述事实，措辞上都不写"已停机"——
         * 这三个事件不改变任何控制状态，电机该在哪儿还在哪儿。
         * 偏了多少也一并打出来：只报"没到位"，操作者还得再敲一次STATUS
         * 才知道是差一点点还是根本没动。
         */
        case MOTOR_MGR_EVENT_POSITION_REACHED:
        {
            char angle[24];
            char text[112];

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "POSITION REACHED: %s DEG\r\n", angle);
            Motor_Print(id, text);
            break;
        }

        case MOTOR_MGR_EVENT_POSITION_NOT_REACHED:
        {
            char angle[24];
            char target[24];
            char text[144];

            AngleText(info->angle_deg, angle, sizeof(angle));
            AngleText(info->target_angle_deg, target, sizeof(target));
            snprintf(text, sizeof(text),
                     "NOT REACHED: %s DEG, TARGET %s; DRIVER STILL TRYING\r\n",
                     angle, target);
            Motor_Print(id, text);
            break;
        }

        case MOTOR_MGR_EVENT_POSITION_DEPARTED:
        {
            char angle[24];
            char target[24];
            char text[144];

            AngleText(info->angle_deg, angle, sizeof(angle));
            AngleText(info->target_angle_deg, target, sizeof(target));
            snprintf(text, sizeof(text),
                     "LEFT TARGET: %s DEG, TARGET %s; HOLDING\r\n",
                     angle, target);
            Motor_Print(id, text);
            break;
        }

        /* 节点健康。这一组和运行状态无关：空闲的电机掉线也照样报。
         * 措辞上把"接下来该做什么"直接写出来——这两个事件是操作者
         * 唯一会看到的提示，掉线之后不去看STATUS的话，
         * 零点已经作废这件事在别处没有任何提示。
         */
        case MOTOR_MGR_EVENT_NODE_OFFLINE:
        {
            /* 掉线必然作废零点，所以这句不用看info->zero_valid——
             * 它在这个事件里恒为0（含义是"事件之后还作不作数"）。
             */
            Motor_Print(id, "NODE OFFLINE: ZERO INVALIDATED; "
                            "PRESS Z AFTER RECOVERY\r\n");
            break;
        }

        case MOTOR_MGR_EVENT_NODE_ONLINE:
        {
            /* 这里才要看：首次上线时本来就没有零点（没什么可作废的），
             * 掉线后回来才是"零点刚被清掉、动之前必须先按Z"。
             */
            Motor_Print(id, (info->zero_valid != 0U)
                                ? "NODE ONLINE\r\n"
                                : "NODE ONLINE: NO ZERO; "
                                  "PRESS Z BEFORE MOVING\r\n");
            break;
        }

        case MOTOR_MGR_EVENT_AXIS_ERROR:
        {
            /* 只报码，不提示怎么清。清驱动器锁存错误目前只有
             * BURST <ID> <COUNT> 这一条路（它是发送队列诊断，
             * 顺带逐帧发CLEAR_ERRORS），提示一个日常命令会把
             * 一条诊断路径说成常规操作。码本身在STATUS里也有。
             */
            char text[128];
            snprintf(text, sizeof(text),
                     "AXIS ERROR: CODE %lu (0x%08lX)\r\n",
                     (unsigned long)info->axis_error,
                     (unsigned long)info->axis_error);
            Motor_Print(id, text);
            break;
        }

        /* 反馈丢失。速度模式下紧接着会再来一条 STOP SCHEDULED
         * （这条事件自己不带"已停机"，因为位置模式下它不停机），
         * 所以这里只描述事实，停没停看下一行。
         */
        case MOTOR_MGR_EVENT_FEEDBACK_LOST:
        {
            char angle[24];
            char text[128];

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "FEEDBACK LOST: NO POSITION FRAMES; ANGLE %s\r\n", angle);
            Motor_Print(id, text);
            break;
        }

        case MOTOR_MGR_EVENT_GROUP_SENT:
        {
            char text[80];
            snprintf(text, sizeof(text), "GROUP SENT %u/%u\r\n",
                     (unsigned int)info->group_sent,
                     (unsigned int)info->group_total);
            UART_Print(text);
            break;
        }

        case MOTOR_MGR_EVENT_GROUP_INCOMPLETE:
        {
            char text[128];
            char reason[48];

            /* 复用单台目标的拒绝文案：卡住的原因就是同一套返回码，
             * 换一份说法只会让两边慢慢对不上。文案自带\r\n，
             * 这里先把它掐掉好塞进一整行里。
             */
            snprintf(reason, sizeof(reason), "%s",
                     TargetRejectText((MotorManager_Result)info->reject_reason));
            size_t n = strlen(reason);
            while (n > 0U && (reason[n - 1U] == '\r' || reason[n - 1U] == '\n'))
                reason[--n] = '\0';

            snprintf(text, sizeof(text),
                     "GROUP INCOMPLETE: %u/%u SENT; STUCK AT NODE %u: %s\r\n",
                     (unsigned int)info->group_sent,
                     (unsigned int)info->group_total,
                     (unsigned int)id, reason);
            UART_Print(text);
            /* 已经发出去的那几台照常执行自己的目标，不会自己停下来。
             * 软件不替操作者决定整组要不要收场，但必须把这件事说明白——
             * 不说的话，一条"部分下发"在操作者眼里和"整组失败"没区别。
             */
            UART_Print("ALREADY SENT MOTORS KEEP MOVING; STOP ALL IF NEEDED\r\n");
            break;
        }

        /* ---- 力矩探针 ----
         *
         * APPLIED和ENDED成对出现，两边都带上申请的那个力矩值：
         * 探针的结论就是"给这个数、发生了什么"，两个数分开报
         * 还得靠人去对，对错了就等于实验白做。
         */
        case MOTOR_MGR_EVENT_TORQUE_FF_APPLIED:
        case MOTOR_MGR_EVENT_TORQUE_MODE_APPLIED:
        {
            char angle[24];
            char text[160];
            const char *what =
                (event == MOTOR_MGR_EVENT_TORQUE_FF_APPLIED)
                ? "TORQUE FF" : "TORQUE MODE";

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "%s APPLIED: %.3f N.m; ANGLE %s\r\n",
                     what, (double)info->torque_nm, angle);
            Motor_Print(id, text);
            break;
        }

        case MOTOR_MGR_EVENT_TORQUE_FF_ENDED:
        case MOTOR_MGR_EVENT_TORQUE_MODE_ENDED:
        {
            char angle[24];
            char text[192];
            const char *what =
                (event == MOTOR_MGR_EVENT_TORQUE_FF_ENDED)
                ? "TORQUE FF" : "TORQUE MODE";

            AngleText(info->angle_deg, angle, sizeof(angle));
            snprintf(text, sizeof(text),
                     "%s ENDED: %.3f N.m AFTER %u ms (%s); ANGLE %s\r\n",
                     what, (double)info->torque_nm,
                     (unsigned int)info->torque_elapsed_ms,
                     TorqueEndText(info->torque_end_reason), angle);
            Motor_Print(id, text);

            /* 撤下不等于停住：被负载推着的关节会继续动，
             * 而且力矩探针跑完之后电机停在IDLE，位置保持已经没了。
             * 这两件事都不在事件本身里，必须说出来。
             */
            if (info->torque_end_reason == MOTOR_MGR_TORQUE_END_EXPIRED ||
                info->torque_end_reason == MOTOR_MGR_TORQUE_END_REQUESTED)
            {
                Motor_Print(id, "STOPPING; POSITION HOLD LOST: SEND P AGAIN\r\n");
            }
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

    /* 急停检查必须排在"停止未确认"之前。
     *
     * 急停期间那一条几乎总会命中（管理层已经给每台登记了停止），
     * 于是操作者看到的是"等一会儿，或者重按X"——而真正该做的是解除急停。
     * 这正是头文件里提醒过的"前置拦截会掩盖本层的真实返回码"，
     * 所以这里不是多加一道检查，而是把更靠前的那个原因先说清楚。
     *
     * X不拦：停止本来就是急停要的结果。
     */
    /* 跟随仲裁排在急停之前，是因为**它俩不会同时成立**：
     * 急停一锁存，跟随下一拍就自己退出了，ControlledNode随即变成0xFF。
     * 所以这里命中就说明没有急停，先说跟随这条更贴切。
     */
    if (command == 'X' || command == 'x')
    {
        /* X是对受控电机唯一放行的命令：停止必须能随时打断跟随。
         * 先取消跟随、再照常请求停止——顺序不能反，
         * 否则取消跟随那一步还会多下发一帧目标。
         */
        ImuFollow_NotifyExternalStop();
    }
    else if (BlockIfFollowing(node_id, "MOTOR COMMAND") != 0U)
    {
        return;
    }

    if (command != 'X' && command != 'x' &&
        MotorManager_IsEmergencyStopped() != 0U)
    {
        Motor_Print(node_id, "EMERGENCY STOP: SEND ESTOP CLEAR\r\n");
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

/* 到位跟踪的补充行。没有目标时一个字都不打——"曾经到过位"不是当前状态，
 * 每次STATUS都带出来只会让人以为现在还在位。
 */
static void PrintArrivalStatus(uint8_t node_id,
                               const MotorManager_Status *status)
{
    if (status->position_commanded == 0U) return;

    char text[120];

    snprintf(text, sizeof(text),
             "TARGET=%.2f err=%+.2f deg %s\r\n",
             (double)status->position_target_deg,
             (double)status->position_error_deg,
             status->position_arrived != 0U ? "AT TARGET" : "MOVING");
    Motor_Print(node_id, text);
}

/* 输出状态时同时报告心跳在线和位置新鲜度。
 * OFFLINE时的state/error只是上次缓存，不能当作当前状态。
 */
static void PrintStatus(uint8_t node_id)
{
    MotorManager_Status status;
    char text[208];

    if (MotorManager_GetStatus(node_id, &status) != MOTOR_MGR_ACCEPTED)
    {
        UART_Print("NODE NOT CONFIGURED\r\n");
        return;
    }

    if (status.feedback_valid != 0U && isfinite(status.position_rev))
    {
        snprintf(text, sizeof(text),
                 "%s fresh=%u zero=%u ANGLE=%.2f deg pos_raw=%.3f state=%u error=0x%08lX "
                 "vel_rpm=%.6g run=%u stop=%u\r\n",
                 status.online != 0U ? "ONLINE" : "OFFLINE",
                 (unsigned int)status.feedback_fresh,
                 (unsigned int)status.zero_valid,
                 (double)status.angle_deg,
                 (double)status.position_rev,
                 (unsigned int)status.axis_state,
                 (unsigned long)status.axis_error,
                 (double)status.output_velocity_deg_s / 6.0,
                 (unsigned int)status.run_requested, (unsigned int)status.stop_pending);
    }
    else
    {
        snprintf(text, sizeof(text), "%s NO POSITION state=%u error=0x%08lX\r\n",
                 status.online != 0U ? "ONLINE" : "OFFLINE",
                 (unsigned int)status.axis_state,
                 (unsigned long)status.axis_error);
    }
    Motor_Print(node_id, text);

    /* 跟在这一行后面，手动STATUS和每秒那条轮询输出都自动带上。
     * 挂在这里而不是挂到各个调用点：三个调用点各挂一次迟早会漏。
     */
    PrintArrivalStatus(node_id, &status);

    /* 力矩只在真的有内容时多打一行。
     *
     * ARMING单独给一句话，不和两个ACTIVE合并：ARMING期间力矩**还没出力**，
     * 把三档说成一个"有力矩"会让人以为关节已经在受力了，而这时候
     * 关节恰恰是软的（正在走IDLE→切模式那一段）。
     */
    if (status.torque_phase == MOTOR_MGR_TORQUE_MODE_ARMING)
    {
        Motor_Print(node_id, "TORQUE ARMING: NOT APPLIED YET\r\n");
    }
    else if (status.torque_phase != MOTOR_MGR_TORQUE_NONE)
    {
        snprintf(text, sizeof(text),
                 "TORQUE %s: %.3f N.m LEFT %lu ms\r\n",
                 status.torque_phase == MOTOR_MGR_TORQUE_FF_ACTIVE
                     ? "FF" : "MODE",
                 (double)status.torque_nm,
                 (unsigned long)status.torque_remaining_ms);
        Motor_Print(node_id, text);
    }
}

/* 上位机从当前绑定表读取节点与单位，避免把台架“两台”的接线写死。 */
static void PrintDeviceList(void)
{
    char text[160];
    uint8_t count = 1U; /* M2006条目 */
    snprintf(text, sizeof(text), "DEVICE M2006 id=%u bus=1 max_rpm=%.6g\r\n",
             (unsigned int)M2006_ESC_ID, (double)M2006_MAX_OUTPUT_RPM);
    UART_Print(text);
    for (uint8_t i = 0U; i < MotorManager_GetNodeCount(); ++i)
    {
        const uint8_t id = MotorManager_GetNodeId(i);
        MotorConfig config;
        if (MotorManager_GetNodeConfig(id, &config) != MOTOR_MGR_ACCEPTED) continue;
        snprintf(text, sizeof(text),
                 "DEVICE STW id=%u bus=%u ratio=%.6g min_deg=%.6g max_deg=%.6g max_rev_s=%.6g pos_max_deg_s=%.9g\r\n",
                 (unsigned int)id, (unsigned int)config.bus_index + 1U,
                 (double)config.gear_ratio, (double)config.min_angle_deg,
                 (double)config.max_angle_deg, (double)config.max_velocity_rev_s,
                 (double)MotorManager_GetPositionSpeedLimitDegS(&config));
        UART_Print(text);
        count++;
    }
    snprintf(text, sizeof(text), "DEVICE LIST DONE count=%u\r\n", (unsigned int)count);
    UART_Print(text);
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

    /* 整组只要含受控节点就整组拒绝，不把那一台挑出来跳过。
     *
     * 为什么不是"跳过它、发其余的"：GROUP的语义是一次协调动作，
     * 少发一台之后那台电机会被跟随拽走、其余的按目标走，
     * 操作者拿到的是一个自己没有要求的姿态，而且从回复上看不出来。
     * 整组拒绝至少是明确的。
     */
    {
        uint8_t controlled = ImuFollow_ControlledNode();

        if (controlled != 0xFFU)
        {
            for (uint8_t i = 0U; i < count; i++)
            {
                if (targets[i].node_id == controlled)
                {
                    char text[112];
                    snprintf(text, sizeof(text),
                             "GROUP REJECTED: ID %u IS FOLLOWING, "
                             "SEND FOLLOW OFF FIRST\r\n",
                             (unsigned int)controlled);
                    UART_Print(text);
                    return;
                }
            }
        }
    }

    /* 第二部分：整组检查通过后受理。
     * 目标可能分布在不同总线上，管理模块按各电机自己的句柄发送。
     *
     * 受理不等于发完：帧是分批发的，管理模块按2毫秒的节拍一帧一帧推，
     * 八台大约十几毫秒发完。这里只报"收到、开始发"，发完或发不出去
     * 由GROUP_SENT/GROUP_INCOMPLETE事件回报——中途不再输出，
     * 免得把主循环的节拍拖慢。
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
    snprintf(text, sizeof(text), "GROUP ACCEPTED %u TARGETS\r\n",
             (unsigned int)count);
    UART_Print(text);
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

/* WD <MS>：设置主机失联超时，0表示关闭；WD不带参数时只查询当前值。
 *
 * 默认关闭（见motor_manager.h里这段的说明）：当前的主机就是串口终端本身，
 * 手动敲一条速度命令之后就不再输入了，默认打开的话每次速度启动都会在
 * 半秒后被自己停掉，看起来像故障。要验证保护是否真的生效，就显式打开它：
 *   WD 500  →  S 8 2  →  停手不敲，半秒后应当看到 HOST LINK LOST
 * 这个操作本身就是接Jetson之前最有价值的一次预演。
 *
 * 接Jetson时应当常开，并且把"周期性心跳命令也要喂狗"写进协议：
 * 只靠"有命令才喂狗"的话，一条长动作命令执行期间主机不说话，
 * 还是会被判失联。
 */
static void HandleWatchdog(char *args)
{
    char text[96];

    if (*args == '\0')
    {
        uint32_t ms = MotorManager_GetHostTimeout();

        if (ms == 0U)
            snprintf(text, sizeof(text),
                     "HOST WATCHDOG: OFF (WD <MS> TO ENABLE)\r\n");
        else
            snprintf(text, sizeof(text),
                     "HOST WATCHDOG: %lu MS\r\n", (unsigned long)ms);

        UART_Print(text);
        return;
    }

    char *end;
    errno = 0;
    long ms = strtol(args, &end, 10);

    /* 上界只是防手滑：十分钟以上的看门狗等于没有，但要挡住输错的超大值 */
    if (end == args || errno != 0 || ms < 0L || ms > 600000L)
    {
        UART_Print("FORMAT: WD <MS> (0=OFF, JETSON USE 500)\r\n");
        return;
    }

    while (isspace((unsigned char)*end)) end++;
    if (*end != '\0')
    {
        UART_Print("FORMAT: WD <MS> (0=OFF, JETSON USE 500)\r\n");
        return;
    }

    MotorManager_SetHostTimeout((uint32_t)ms);

    if (ms == 0L)
        snprintf(text, sizeof(text), "HOST WATCHDOG OFF\r\n");
    else
        snprintf(text, sizeof(text), "HOST WATCHDOG ON: %ld MS\r\n", ms);

    UART_Print(text);
}

/* 急停的状态查询与解除。
 *
 * 解除刻意做成串口命令、而不是"再按一下板载按键"：
 * 同一个按键既锁存又解除，等于给误触留了个入口——手在按键上多停一下、
 * 或者连按两下，急停就被解除了，而现场可能还没安全。
 * 走串口意味着上位机在看着、有记录，也逼着人做一次明确的动作。
 *
 * 本函数不判断"现在解除安不安全"，那是操作者的责任；它只挡住一种
 * 明显自相矛盾的情况：按键还按着就解除，下一轮又会被立刻重新锁存，
 * 那样会让人以为解除成功了。
 */
static void HandleEstop(char *args)
{
    if (*args == '\0')
    {
        UART_Print(MotorManager_IsEmergencyStopped() != 0U
                   ? "EMERGENCY STOP: LATCHED (ESTOP CLEAR TO RESUME)\r\n"
                   : "EMERGENCY STOP: NOT LATCHED\r\n");
        return;
    }

    if (strcmp(args, "CLEAR") != 0)
    {
        UART_Print("FORMAT: ESTOP [CLEAR]\r\n");
        return;
    }

    /* 按键电平判断就是解除这一步需要的去抖：按住不放时读到的始终是按下，
     * 松手之后才可能通过，不需要另设延时窗口。
     */
    if (BSP_Key_IsDown() != 0U)
    {
        UART_Print("ESTOP NOT CLEARED: KEY STILL PRESSED\r\n");
        return;
    }

    MotorManager_ClearEmergencyStop();

    /* 只报"锁存已解除"，不报"电机可以动了"：解除之后各台仍停在IDLE，
     * 一切重新启动都要显式下命令。要确认它们真的停着，看STATUS ALL。
     */
    UART_Print("EMERGENCY STOP CLEARED; MOTORS STAY IDLE UNTIL RESTARTED\r\n");
}

/* ------------------------------------------------------------------
 * 力矩探针
 *
 * 两条命令对应两条路线，措辞上刻意把风险差别摆出来：
 *   FF <ID> <N.m> <ms>        位置保持中叠加力矩前馈（位置环兜着）
 *   TQ <ID> <N.m> <ms> <A>    纯力矩模式（位置环不在了）
 *   TCLEAR <ID>               撤下当前生效的那个
 *
 * 参数不用默认值。力矩和时长都是会造成后果的数，让操作者每次都写全，
 * 比给一个"没写就是XX"的规则更安全——那个规则迟早会被忘掉。
 * ------------------------------------------------------------------ */

/* 取一个浮点参数，并把游标推到下一个参数。失败时打印提示并返回0。
 * name只用于提示文字，让人知道是哪一个参数写错了。
 */
static uint8_t ParseFloatArg(char **cursor, const char *name, float *out)
{
    char *end;

    while (isspace((unsigned char)**cursor)) (*cursor)++;
    if (**cursor == '\0')
    {
        char text[64];
        snprintf(text, sizeof(text), "FORMAT: MISSING %s\r\n", name);
        UART_Print(text);
        return 0U;
    }

    errno = 0;
    float value = strtof(*cursor, &end);
    if (end == *cursor || errno != 0 || !isfinite(value) ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        char text[64];
        snprintf(text, sizeof(text), "FORMAT: BAD %s\r\n", name);
        UART_Print(text);
        return 0U;
    }

    while (isspace((unsigned char)*end)) end++;
    *cursor = end;
    *out = value;
    return 1U;
}

/* 取一个毫秒参数，只接受非负整数 */
static uint8_t ParseMsArg(char **cursor, uint32_t *out)
{
    char *end;

    while (isspace((unsigned char)**cursor)) (*cursor)++;
    if (**cursor == '\0')
    {
        UART_Print("FORMAT: MISSING MS\r\n");
        return 0U;
    }

    errno = 0;
    long value = strtol(*cursor, &end, 10);
    if (end == *cursor || errno != 0 || value < 0 ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        UART_Print("FORMAT: BAD MS\r\n");
        return 0U;
    }

    while (isspace((unsigned char)*end)) end++;
    *cursor = end;
    *out = (uint32_t)value;
    return 1U;
}

/* 受理之后统一打印一行"要盯什么"。
 * 探测期间真正值得看的是三件事：角度有没有变（说明力矩起作用了）、
 * 变的方向、以及撤下之后回不回到原处。所以直接把这几条提示出来，
 * 而不是留给操作者自己猜该记哪些数。
 */
static void PrintTorqueAccepted(uint8_t node_id, const char *what,
                                float torque_nm, uint32_t duration_ms)
{
    char text[128];
    snprintf(text, sizeof(text),
             "%s ACCEPTED: %.3f N.m FOR %lu ms; WATCH ANGLE\r\n",
             what, (double)torque_nm, (unsigned long)duration_ms);
    Motor_Print(node_id, text);
}

/* FF/TQ/TCLEAR的共用部分：解析ID，再按命令分发 */
static void HandleTorque(const char *name, char *args)
{
    uint8_t node_id;

    if (ParseNodeId(&args, &node_id) == 0U) return;

    /* 跟随期间三条力矩命令一律拒绝。
     * 位置目标那一帧和FF前馈共用同一条0x0C，跟随一旦下发目标，
     * 前馈就被抹成0了；而TQ模式会直接拆掉位置环，跟随下一步就会
     * 因为"不在闭环"退出——那是一条会把力矩留在关节上的退出路径。
     * 所以这里先挡住，让操作者显式决定要哪一个。
     */
    if (BlockIfFollowing(node_id, "TORQUE COMMAND") != 0U) return;

    if (strcmp(name, "TCLEAR") == 0)
    {
        if (*args != '\0')
        {
            UART_Print("FORMAT: TCLEAR <ID>\r\n");
            return;
        }

        MotorManager_Result result = MotorManager_ClearTorque(node_id);

        if (result == MOTOR_MGR_ACCEPTED)
        {
            /* 只报"已经撤下"，不报"电机不动了"：撤下和停住是两件事，
             * 后者要看IDLE CONFIRMED或STATUS。
             */
            Motor_Print(node_id,
                        "TORQUE CLEARED; WAIT FOR IDLE CONFIRMED\r\n");
        }
        else
        {
            Motor_Print(node_id, TorqueRejectText(result));
        }
        return;
    }

    float torque_nm;
    uint32_t duration_ms;

    if (ParseFloatArg(&args, "N.m", &torque_nm) == 0U) return;
    if (ParseMsArg(&args, &duration_ms) == 0U) return;

    MotorManager_Result result;

    if (strcmp(name, "FF") == 0)
    {
        if (*args != '\0')
        {
            UART_Print("FORMAT: FF <ID> <N.m> <MS>\r\n");
            return;
        }

        result = MotorManager_ProbeTorqueFeedForward(
            node_id, torque_nm, duration_ms);

        if (result == MOTOR_MGR_ACCEPTED_SENT)
        {
            PrintTorqueAccepted(node_id, "TORQUE FF", torque_nm, duration_ms);
        }
        else
        {
            Motor_Print(node_id, TorqueRejectText(result));
        }
        return;
    }

    /* TQ还需要一个电流上限。它不是可选项，所以在格式提示里也带上 */
    float current_lim_a;

    if (ParseFloatArg(&args, "A", &current_lim_a) == 0U) return;
    if (*args != '\0')
    {
        UART_Print("FORMAT: TQ <ID> <N.m> <MS> <A>\r\n");
        return;
    }

    /* 这一条是真的会给关节一个恒定力。受理之前把话说清楚，
     * 受理之后由事件回调报进度——受理只是第一步，力矩要等到
     * TORQUE MODE APPLIED才算真的出去。
     */
    UART_Print("WARNING: PURE TORQUE MODE; NO POSITION LOOP; "
               "HAND ON THE POWER SWITCH\r\n");

    result = MotorManager_StartTorqueMode(
        node_id, torque_nm, duration_ms, current_lim_a);

    if (result == MOTOR_MGR_ACCEPTED)
    {
        char text[96];
        snprintf(text, sizeof(text),
                 "TORQUE MODE ARMING: %.3f N.m, LIMIT %.2f A, %lu ms\r\n",
                 (double)torque_nm, (double)current_lim_a,
                 (unsigned long)duration_ms);
        Motor_Print(node_id, text);
    }
    else
    {
        Motor_Print(node_id, TorqueRejectText(result));
    }
}

/* ------------------------------------------------------------------
 * 整行命令
 * ------------------------------------------------------------------ */

/* 只观察一台关节。不会调用任何电机控制接口；P/S/TQ等使节点离开IDLE后
 * 自动暂停识别，防止把电机自己带动的动作说成人的动作。 */
static MotionObserver motion_observer;
static uint8_t observer_enabled;
static uint8_t observer_node;
static uint32_t observer_print_tick;

static void HandleObserver(char *args)
{
    if (strcmp(args, "OFF") == 0) {
        observer_enabled = 0U;
        MotionObserver_Reset(&motion_observer);
        UART_Print("OBS OFF (NO MOTOR COMMAND SENT)\r\n");
        return;
    }
    uint8_t id;
    if (ParseNodeId(&args, &id) == 0U) return;
    if (*args != '\0') {
        UART_Print("FORMAT: OBS <ID> / OBS OFF\r\n");
        return;
    }
    observer_node = id;
    observer_enabled = 1U;
    observer_print_tick = HAL_GetTick();
    MotionObserver_Reset(&motion_observer);
    UART_Print("OBS READ ONLY: X <ID>, WAIT IDLE CONFIRMED, Z <ID>; "
               "THEN MOVE SUPPORTED JOINT BY HAND. NO ASSIST OUTPUT.\r\n");
}

static void ProcessObserver(void)
{
    if (observer_enabled == 0U) return;
    MotorManager_Status s;
    const char *reason = NULL;
    uint32_t now = HAL_GetTick();
    if (MotorManager_GetStatus(observer_node, &s) != MOTOR_MGR_ACCEPTED)
        reason = "NO NODE";
    else if (MotorManager_IsEmergencyStopped()) reason = "ESTOP";
    else if (!s.online || !s.feedback_valid || !s.feedback_fresh ||
             (uint32_t)(now - s.feedback_tick) > 300U) reason = "NO FRESH FEEDBACK";
    else if (s.axis_error != 0U) reason = "AXIS ERROR";
    else if (!s.zero_valid) reason = "NEEDS Z";
    else if (s.axis_state != 1U || s.run_requested || s.start_pending ||
             s.stop_pending || s.stop_failed || s.torque_phase != MOTOR_MGR_TORQUE_NONE)
        reason = "NEEDS CONFIRMED IDLE";
    else if (!isfinite(s.angle_deg) || !isfinite(s.output_velocity_deg_s))
        reason = "INVALID FEEDBACK";

    MotionState previous = motion_observer.state;
    if (reason != NULL) MotionObserver_Reset(&motion_observer);
    else MotionObserver_Update(&motion_observer, s.angle_deg,
                               s.output_velocity_deg_s, s.feedback_tick);

    /* 5Hz足够观察动作，不用每一帧都打印，保留串口和CAN处理时间。
     * 暂停时降到1Hz；数据恢复后重新积累证据，不沿用断线前的方向。 */
    uint32_t period = reason != NULL ? 1000U : 200U;
    if (previous == motion_observer.state &&
        (uint32_t)(now - observer_print_tick) < period) return;
    observer_print_tick = now;
    char text[160];
    if (reason != NULL)
        snprintf(text, sizeof(text), "OBS ID=%u PAUSED: %s\r\n",
                 (unsigned int)observer_node, reason);
    else
        snprintf(text, sizeof(text), "OBS ID=%u %s angle=%.2f deg vel=%.2f deg/s OUTPUT=NONE\r\n",
                 (unsigned int)observer_node, MotionObserver_Name(motion_observer.state),
                 (double)s.angle_deg, (double)motion_observer.filtered_velocity);
    UART_Print(text);
}

/* 遥测只选一台STW，每100ms最多查询和显示各一次。
 * 独立记序号：数据失效或没有回包时不把旧力矩重复画成新点。 */
#define TORQUE_STREAM_PERIOD_MS   100U
#define TORQUE_STREAM_TIMEOUT_MS  500U
#define TORQUE_STREAM_RETRY_MS    1000U
static struct
{
    uint8_t enabled;
    uint8_t node;
    uint8_t missing_reported;
    uint32_t sequence;
    uint32_t poll_tick;
    uint32_t request_tick;
    uint32_t sample_tick;
} torque_stream;

static void HandleTorqueStream(char *args)
{
    if (strcmp(args, "OFF") == 0)
    {
        torque_stream.enabled = 0U;
        UART_Print("TSTREAM OFF\r\n");
        return;
    }
    if (*args == '\0')
    {
        UART_Print("FORMAT: TSTREAM <STW-ID> / TSTREAM OFF\r\n");
        return;
    }

    uint8_t id;
    if (ParseNodeId(&args, &id) == 0U) return;
    if (*args != '\0')
    {
        UART_Print("FORMAT: TSTREAM <STW-ID> / TSTREAM OFF\r\n");
        return;
    }
    STW_TorqueFeedback sample;
    if (MotorManager_GetDriveTorque(id, &sample) != MOTOR_MGR_ACCEPTED) return;

    const uint32_t now = HAL_GetTick();
    torque_stream.node = id;
    torque_stream.sequence = sample.sequence;
    torque_stream.poll_tick = now - TORQUE_STREAM_PERIOD_MS;
    torque_stream.request_tick = torque_stream.poll_tick;
    torque_stream.sample_tick = now;
    torque_stream.missing_reported = 0U;
    torque_stream.enabled = 1U;
    Motor_Print(id, "TSTREAM ON, UP TO 10Hz, WAITING FOR DRIVE TORQUE\r\n");
}

static void ProcessTorqueStream(void)
{
    if (torque_stream.enabled == 0U) return;
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - torque_stream.poll_tick) < TORQUE_STREAM_PERIOD_MS) return;
    torque_stream.poll_tick = now;

    const unsigned int id = torque_stream.node;
    MotorManager_Status status;
    STW_TorqueFeedback sample;
    const uint8_t online =
        MotorManager_GetStatus(torque_stream.node, &status) == MOTOR_MGR_ACCEPTED &&
        status.online != 0U;
    if (online &&
        MotorManager_GetDriveTorque(torque_stream.node, &sample) == MOTOR_MGR_ACCEPTED &&
        sample.valid != 0U && sample.sequence != torque_stream.sequence &&
        (uint32_t)(now - sample.tick_ms) <= TORQUE_STREAM_TIMEOUT_MS)
    {
        torque_stream.sequence = sample.sequence;
        torque_stream.sample_tick = sample.tick_ms;
        torque_stream.missing_reported = 0U;

        /* 字段名含节点号和单位，串口助手会各建一条曲线。
         * 角度是最近的有效输出轴角度，未设零点或失鲜时只输出力矩。
         * [t_ms:...] 是STM32收到力矩帧的时间；方括号避免被识别成曲线。 */
        char text[192];
        if (status.feedback_fresh && status.zero_valid &&
            isfinite(status.position_rev) && isfinite(status.angle_deg))
        {
            snprintf(text, sizeof(text),
                     "stw%u_drive_torque_nm=%.6g stw%u_torque_target_nm=%.6g "
                     "stw%u_angle_deg=%.6g [t_ms:%lu]\r\n",
                     id, (double)sample.feedback_nm, id, (double)sample.setpoint_nm,
                     id, (double)status.angle_deg, (unsigned long)sample.tick_ms);
        }
        else
        {
            snprintf(text, sizeof(text),
                     "stw%u_drive_torque_nm=%.6g stw%u_torque_target_nm=%.6g [t_ms:%lu]\r\n",
                     id, (double)sample.feedback_nm, id, (double)sample.setpoint_nm,
                     (unsigned long)sample.tick_ms);
        }
        UART_Print(text);
    }

    /* 长时间没有回包时，探测降到1Hz；电机不在线时管理层直接拒绝。 */
    const uint8_t missing =
        (uint32_t)(now - torque_stream.sample_tick) >= TORQUE_STREAM_TIMEOUT_MS;
    if (missing && torque_stream.missing_reported == 0U)
    {
        Motor_Print(torque_stream.node, online
                    ? "TSTREAM NO FRESH 0x1C REPLY; CHECK CAN / DRIVE FIRMWARE\r\n"
                    : "TSTREAM WAITING: NODE OFFLINE\r\n");
        torque_stream.missing_reported = 1U;
    }
    /* 即使队列有空位，停止、启动等控制任务也优先；查询失败不阻塞重发。 */
    const uint32_t request_period = missing ? TORQUE_STREAM_RETRY_MS : TORQUE_STREAM_PERIOD_MS;
    if (online && (uint32_t)(now - torque_stream.request_tick) >= request_period)
    {
        torque_stream.request_tick = now;
        (void)MotorManager_RequestDriveTorque(torque_stream.node);
    }
}

/* 支持POS 1 5、P 1、Z 1、X 1等；单字符指令始终控制默认节点8。
 * STATUS 1 / STATUS ALL用于查询，不会使电机运动。
 * BURST <ID> <COUNT>是发送队列诊断，绕过所有状态检查连续发帧，
 * 队列满就重试，直到COUNT帧全部入队。
 * FF/TQ/TCLEAR是力矩探针，走HandleTorque（管理模块那侧的门控一样不少）。
 */
static void HandleLine(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    size_t length = strlen(line);
    while (length > 0U && isspace((unsigned char)line[length - 1U]))
        line[--length] = '\0';
    if (length == 0U) return;

    /* 收到一条完整命令就喂一次看门狗，包括下面会被拒绝的非法命令——
     * 链路是通的这件事比命令本身对不对更重要，一条格式写错的命令
     * 恰恰说明主机还在、只是我们没看懂。
     */
    MotorManager_NotifyHostAlive();
    M2006App_NotifyHostAlive();

    char *args = line;
    while (*args != '\0' && !isspace((unsigned char)*args)) args++;
    if (*args != '\0') *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

#if defined(BENCH_LCD_ENABLED)
    if (strcmp(line, "LCD") == 0 && strcmp(args, "STATUS") == 0)
    {
        BSP_LCD_Status lcd = BSP_LCD_GetStatus();
        if (lcd.state == BSP_LCD_SPI_INIT_FAILED || lcd.state == BSP_LCD_SPI_TX_FAILED)
        {
            char reply[100];
            snprintf(reply, sizeof(reply), "LCD SPI %s FAIL cmd=0x%02X phase=%s hal=%u err=0x%08lX\r\n",
                     lcd.state == BSP_LCD_SPI_INIT_FAILED ? "INIT" : "TX",
                     (unsigned)lcd.command, lcd.data_phase ? "DATA" : "CMD",
                     (unsigned)lcd.hal_status, (unsigned long)lcd.hal_error);
            UART_Print(reply);
        }
        else if (lcd.state == BSP_LCD_FRAME_SENT)
            UART_Print("LCD SPI FRAME SENT, BACKLIGHT PWM ON\r\n");
        else
            UART_Print("LCD STARTING\r\n");
        return;
    }
#endif

    if (strcmp(line, "FORCE") == 0)
    {
        Force6D_HandleCommand(args);
        return;
    }
    if (strcmp(line, "RING") == 0)
    {
        RingForce_HandleCommand(args);
        return;
    }
    if (strcmp(line, "DISP") == 0)
    {
        SpringDisplacement_HandleCommand(args);
        return;
    }
    if (strcmp(line, "M2006") == 0)
    {
        M2006App_HandleCommand(args);
        return;
    }
    if (M2006App_HandleLegacy(line, args)) return;

    if (strcmp(line, "OBS") == 0)
    {
        HandleObserver(args);
        return;
    }
    if (strcmp(line, "TSTREAM") == 0)
    {
        HandleTorqueStream(args);
        return;
    }

    /* IMU命令只读：不调用任何电机接口，也不发CAN帧。 */
    if (strcmp(line, "IMU") == 0)
    {
        IMU_Demo_HandleCommand(args);
        return;
    }

    /* 位置跟随。命令解析和状态全在ImuFollow里，这里只转发——
     * 本层继续只做"串口文本"，不往main这条路上堆算法。
     * 注意PREVIEW/STATUS只读，只有START之后的Process才会发CAN帧。
     */
    if (strcmp(line, "FOLLOW") == 0)
    {
        ImuFollow_HandleCommand(args);
        return;
    }

    /* 全部退出闭环：遍历配置表逐台请求停止，不把节点编号写死，
     * 后续增加电机表项后自动覆盖新节点。
     */
    if (strcmp(line, "STOP") == 0 && strcmp(args, "ALL") == 0)
    {
        M2006App_Stop();
        UART_Print("M2006 ZERO CURRENT REQUESTED; CHECK STATUS 4 FOR SPEED\r\n");
        /* STOP ALL是操作者的收手动作：先取消跟随，再逐台请求停止。
         * 反过来的话，跟随会在停止流程推进期间又下发一帧目标，
         * 那一帧正好落在停止还没确认的窗口里。第一个参数是"外部停止"，
         * 所以这里不再重复请求停止——下面的循环正在做。
         */
        ImuFollow_NotifyExternalStop();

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
        M2006App_PrintStatus();
        for (uint8_t i = 0U; i < MotorManager_GetNodeCount(); i++)
        {
            PrintStatus(MotorManager_GetNodeId(i));
        }
        return;
    }
    if (strcmp(line, "NODES") == 0 && *args == '\0')
    {
        PrintDeviceList();
        return;
    }
    /* 总线诊断：只读，不带参数 */
    if (strcmp(line, "CAN") == 0 && *args == '\0')
    {
        PrintCanDiag();
        return;
    }
    if (strcmp(line, "CANRAW") == 0)
    {
        HandleCanRaw(args);
        return;
    }
    /* 主机失联看门狗：只改软件超时，不碰电机状态 */
    if (strcmp(line, "WD") == 0)
    {
        HandleWatchdog(args);
        return;
    }
    /* 急停：不带参数查状态，ESTOP CLEAR解除。
     * 注意这里只处理"解除"——锁存由板载按键触发，串口锁不上。
     * 上位机要停就发STOP ALL，那是另一件事（只停不锁，可以立刻再启动）。
     */
    if (strcmp(line, "ESTOP") == 0)
    {
        HandleEstop(args);
        return;
    }
    /* 发送队列诊断：会往总线发帧，但只是清错误帧，不改变电机状态 */
    if (strcmp(line, "BURST") == 0)
    {
        HandleBurst(args);
        return;
    }
    /* 力矩探针：三条命令共用一套参数解析，见上面的说明 */
    if (strcmp(line, "FF") == 0 || strcmp(line, "TQ") == 0 ||
        strcmp(line, "TCLEAR") == 0)
    {
        HandleTorque(line, args);
        return;
    }
    /* 此时line是命令名，args是后面的参数文字 */
    if (strcmp(line, "GROUP") == 0)
    {
        HandleGroup(args);
        return;
    }
    uint8_t is_pos = strcmp(line, "POS") == 0;
    uint8_t is_vel = strcmp(line, "VEL") == 0;
    uint8_t is_pvel = strcmp(line, "PVEL") == 0;
    uint8_t is_status = strcmp(line, "STATUS") == 0;
    uint8_t is_single = strlen(line) == 1U && strchr("SsRrXxZzPp+-0", line[0]) != NULL;
    if (!is_pos && !is_vel && !is_pvel && !is_status && !is_single)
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

    if (is_pvel)
    {
        if (BlockIfFollowing(node_id, "PVEL") != 0U) return;
        float speed_deg_s;
        if (!ParseFloatArg(&args, "output deg/s", &speed_deg_s)) return;
        if (*args != '\0' || speed_deg_s <= 0.0f)
        {
            Motor_Print(node_id, "REJECTED: PVEL <STW-ID> <POSITIVE_OUTPUT_DEG_S>\r\n");
            return;
        }
        PrintStartPositionResult(node_id, MotorManager_StartPositionAtSpeed(node_id, speed_deg_s));
    }
    else if (is_vel)
    {
        /* 只增加可填数值的入口；限速、零点、模式与启停仍由管理器把关。
         * 速度单位为电机轴转/秒，正负号沿用配置定义的关节方向。 */
        if (BlockIfFollowing(node_id, "VEL") != 0U) return;
        float velocity;
        if (!ParseFloatArg(&args, "motor rev/s", &velocity)) return;
        if (*args != '\0')
        {
            UART_Print("FORMAT: VEL <STW-ID> <MOTOR_REV_S>\r\n");
            return;
        }
        PrintStartVelocityResult(node_id, MotorManager_StartVelocity(node_id, velocity));
    }
    else if (is_pos)
    {
        /* 和"+/-/0/P/Z"同一个道理：跟随占用期间不接受别的位置目标 */
        if (BlockIfFollowing(node_id, "POS") != 0U) return;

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
        case MOTOR_CONFIG_ERR_NODE_RESERVED:
            return "NODE ID 0 RESERVED FOR IMU (0x10/0x11)";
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
    memset(&can_raw, 0, sizeof(can_raw));
    MotorManager_SetRxObserver(CaptureCanRaw, NULL);
    UART_Print("CANRAW = CAN1 3s RX CAPTURE; CANRAW OFF = CANCEL (READ ONLY)\r\n");
    observer_enabled = 0U;
    torque_stream.enabled = 0U;
    MotionObserver_Reset(&motion_observer);

    /* IMU排在电机管理就绪之后：分流回调注册在管理层的收帧循环上，
     * 那循环本身要先有节点表和总线句柄。注册失败不影响电机侧。
     */
    IMU_Demo_Init();
    /* CAN仍只有管理层读取；0x204完整ID的反馈经辅助分流进入M2006。 */
    if (M2006App_Init(can1, UART_Print) != HAL_OK)
    {
        UART_Print("M2006 INIT FAILED: AUX FRAME REGISTRATION\r\n");
        return HAL_ERROR;
    }

    /* 跟随层排在IMU之后：它的姿态来源就是IMU演示层的只读快照。
     * 传入NULL表示用imu_follow.h的默认参数，目标仍受所选节点的角度限位约束。
     *
     * **Init不会启用跟随。** 这里只是把线接上，没有任何"上电自动开始"的
     * 路径——真要动电机，必须在串口上显式发FOLLOW START。
     */
    ImuFollow_Init(NULL, FollowAttitudeSource, NULL);
    ImuFollow_SetOutput(FollowOutput);

    UART_Print("OBS <ID> / OBS OFF = READ-ONLY MOTION OBSERVER (IDLE + ZERO REQUIRED)\r\n");
    UART_Print("IMU STATUS / IMU STREAM ON|OFF = DM-IMU-L1 ON FDCAN1 "
               "(READ ONLY, NO MOTOR COMMAND)\r\n");
    UART_Print(
    "COMMANDS: S=FORWARD R=REVERSE X=IDLE Z=ZERO P=HOLD "
    "+=10deg -=-10deg 0=ZERO TARGET (DEFAULT ID=8)\r\n");
    UART_Print("STW: 1-3=FDCAN1 5-8=FDCAN2; P/Z/X/S/R <ID>; POS <ID> <DEG>; STATUS <ID>/ALL\r\n");
    UART_Print("M2006: CAN1 C610 ID4; M2006 SPEED <-100..100 OUTPUT_RPM> / STOP / STATUS\r\n");
    UART_Print("M2006 ALIASES: S 4=+30rpm R 4=-30rpm X 4=ZERO CURRENT; NO P/Z/POS/GROUP\r\n");
    UART_Print("STOP ALL = REQUEST IDLE FOR ALL CONFIGURED MOTORS\r\n");
    UART_Print("GROUP EXAMPLE: GROUP 8:5 1:-5\r\n");
    UART_Print("CAN = BUS DIAGNOSTICS (READ ONLY)\r\n");
    UART_Print("RING STATUS / RING STREAM ON|OFF = TWO LOAD CELLS ON USART3\r\n");
    UART_Print("TSTREAM <STW-ID> / TSTREAM OFF = DRIVE TORQUE TELEMETRY\r\n");
    UART_Print("BOARD KEY = EMERGENCY STOP: LATCHES, STOPS ALL; "
               "ESTOP CLEAR TO RESUME\r\n");
    UART_Print("BURST <ID> <COUNT> = TX QUEUE TEST (1..64, NO STATE CHECKS)\r\n");
    UART_Print("WD <MS> = HOST LINK WATCHDOG (0=OFF, JETSON USE 500)\r\n");
    UART_Print("TORQUE PROBE (NEEDS P HOLD FIRST):\r\n");
    UART_Print("  FF <ID> <N.m> <MS> = TORQUE FEED-FORWARD, POSITION LOOP STILL HOLDS\r\n");
    UART_Print("  TQ <ID> <N.m> <MS> <A> = PURE TORQUE MODE, NO POSITION LOOP\r\n");
    UART_Print("  TCLEAR <ID> = REVOKE NOW; HOLD IS LOST, SEND P AGAIN\r\n");
    UART_Print("SPEED MODE NEEDS A ZERO FIRST: Z <ID>, THEN S/R <ID>\r\n");
    UART_Print("FOLLOW (BENCH ONLY, NOT FOR WEARING): PREVIEW/START <ID> "
               "<PITCH|ROLL> <+1|-1>; STATUS; OFF\r\n");
    UART_Print("  START NEEDS Z + P + POSITION READY + A LIVE EULER STREAM; "
               "PREVIEW SENDS NOTHING\r\n");
    UART_Print("POS REPORTS REACHED / NOT REACHED / LEFT TARGET; "
               "SEE STATUS <ID>\r\n");
    UART_Print("NODE OFFLINE/ONLINE+AXIS ERROR REPORTED EVEN WHEN IDLE; "
               "OFFLINE DROPS THE ZERO\r\n");
    return HAL_OK;
}

void MotorTest_Process(void)
{
    /* 管理模块和串口都就绪之后才允许运行 */
    if (test_uart == NULL) return;

    /* 急停排在一切之前：按键是在中断里置的标志，这里第一时间把它变成
     * 管理层的锁存，同一个主循环周期里下面的启动流程就已经会被挡住了。
     * 放在MotorManager_Process之后的话，这一轮启动状态机还能往前走一步。
     *
     * 只上报"按下了"，不在这里判断该不该停——那是管理层的事。
     * 重复按不会重复锁存：RequestEmergencyStop只在锁存边沿报一次事件。
     */
    if (BSP_Key_TakePress() != 0U)
    {
        M2006App_Stop();
        /* 急停是操作者的最高优先级动作，跟随必须当场让路。
         * 只转告、不在这里请求停止——下面那句RequestEmergencyStop
         * 已经会给每台登记停止，跟随自己再发一条只会重复。
         */
        ImuFollow_NotifyExternalStop();
        MotorManager_RequestEmergencyStop();
    }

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

    /* 单次5ms调度；同时检查管理层急停与已启用的主机超时。 */
    M2006App_Process();
    Force6D_Poll();
    RingForce_Poll();
    SpringDisplacement_Process();

    /* 诊断用的发送压力测试：独立于电机状态机，按自己的节奏推进 */
    ProcessBurst();
    ProcessObserver();
    IMU_Demo_Process();
    ProcessCanRaw();

    /* 跟随排在IMU之后：它读的是IMU那一层刚更新过的快照，
     * 顺序反过来的话它每拍拿到的都是上一轮的数据。
     * 未启用时这个调用立刻返回，不做任何事。
     */
    ImuFollow_Process();
    ProcessTorqueStream();

    /* 每秒只打印一台，轮流输出，避免节点增加后刷屏。
     * 两节点时每台每2秒显示一次；状态更新仍持续进行。
     *
     * OBS、IMU STREAM、TSTREAM和FOLLOW在跑时同样让路：几路输出叠在一起就没人看得清，
     * 而且每行printf都要等串口队列，抢的是CAN收帧的时间。
     * 让路只停打印，电机状态照常更新。
     *
     * FOLLOW用IsEngaged而不是IsActive：PREVIEW一帧都不发，但它每200ms
     * 打自己的预览行，和这里的轮转STATUS照样会插花。
     */
    if (observer_enabled == 0U && torque_stream.enabled == 0U &&
        IMU_Demo_IsStreaming() == 0U &&
        ImuFollow_IsEngaged() == 0U &&
        (uint32_t)(HAL_GetTick() - print_tick) >= PRINT_PERIOD_MS)
    {
        uint8_t count = MotorManager_GetNodeCount();

        print_tick = HAL_GetTick();
        PrintStatus(MotorManager_GetNodeId(print_index));
        print_index = (uint8_t)((print_index + 1U) % count);
    }
}
