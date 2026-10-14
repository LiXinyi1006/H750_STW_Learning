/* ==================================================================
 * 单关节 IMU 位置跟随
 *
 *   电机目标 = 启动时的电机角度
 *            + 方向 × 增益 × (IMU当前姿态 − IMU启动姿态)
 *
 * 三条不能动的前提，写在最前面：
 *   1. **IMU的绝对姿态不直接当电机目标**。绝对角度里含着"IMU是怎么装的"
 *      这个未知量，也含着上电瞬间的姿态。只有"相对启动姿态的变化"是有
 *      物理意义的量。所以启用时必须同时捕获IMU参考姿态和电机参考位置，
 *      缺一个这个式子就不成立。
 *   2. **目标只走位置环**。本轮不碰FF/TQ，不实现助力。
 *   3. **不自动启用、不自动恢复**。上电不会自己开始，IMU断线重连也不会
 *      自己接着跑。运动必须由人显式发START——这是这一层唯一的安全入口。
 * ================================================================== */

#include "imu_follow.h"
#include "motor_manager.h"
#include "motor_config.h"
#include "stw_motor.h" /* STW_STATE_CLOSED_LOOP */

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 单步允许计入的最大时间，毫秒。
 *
 * 限速按"度/秒 × 实际间隔"算，但如果主循环卡了500ms才回来，直接按
 * 500ms乘以速率会一步跳5°。这里把单步的时间封顶到60ms（一步最多0.6°）。
 *
 * 为什么封顶是安全的：目标每个周期都从**当前姿态**重算，不存在
 * "欠了多久要补回来"这回事——没有轨迹在排队，也就没有滞后的补偿问题。
 * 封顶只是让单步的跳变更小，不改变最终的落点。
 */
#define IMU_FOLLOW_MAX_DT_MS 60U

/* 跟随期间的打印周期，毫秒。控制20ms、打印200ms——两者不是一个东西：
 * 控制要快是因为目标得跟得上手，打印要慢是因为串口输出本身是
 * 阻塞排队的中断开销，每20ms打一行会把主循环拖垮。
 * 按50Hz控制、5Hz打印，正好是10个控制周期打一行。
 */
#define IMU_FOLLOW_PRINT_PERIOD_MS 1000U

/* ------------------------------------------------------------------
 * 状态
 * ------------------------------------------------------------------ */

static ImuFollow_Config cfg;
static ImuFollow_AttitudeProvider provider;
static void *provider_user;
static ImuFollow_Output output;

static ImuFollow_Status st;

/* 节点固定配置的副本，START时取一次。配置表运行时不变，不必每周期查。 */
static MotorConfig node_cfg;

/* 启动后是否已经度过"武装"窗口。没度过之前一帧目标都不发。 */
static uint8_t armed;
/* 武装窗口开始时欧拉角的更新序号，用来数这段时间里来了几个新帧。 */
static uint32_t arm_start_seq;

/* 上一个控制周期的姿态值，只用于跳变判定。 */
static float imu_prev_deg;
static uint8_t imu_prev_valid;

/* 最近一次读到的电机实际角度，供STATUS显示。 */
static float motor_angle_deg;
static uint8_t motor_angle_valid;

/* 连续发送失败。用独立标记而不是拿busy_since==0当哨兵：
 * HAL_GetTick()上电瞬间就是0，拿0当"没在失败"会漏掉那一次。 */
static uint32_t busy_since;
static uint8_t busy_active;

/* 主机看门狗判定失联的标记，由应用层转告，处理一次后清掉。 */
static uint8_t host_lost_flag;

static uint32_t start_tick;
static uint32_t control_tick;
static uint32_t print_tick;

/* ------------------------------------------------------------------
 * 输出
 * ------------------------------------------------------------------ */

static void Print(const char *text)
{
    if (output != NULL) output(text);
}

static void Printf(const char *fmt, ...)
{
    if (output == NULL) return;

    char buf[192];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    output(buf);
}

/* ------------------------------------------------------------------
 * 小工具
 * ------------------------------------------------------------------ */

/* 把角度差折到(-180,180]。欧拉角的偏航/横滚在±180处会回绕：
 * 从+179.9°转到-179.9°，原始差是-359.8°，但实际只动了0.2°。
 * 不折的话，跨过±180那一下会被算成"往反方向猛转一圈"，
 * 电机目标会瞬间被限幅到一个完全错误的地方，同时撞上跳变判定。
 *
 * 姿态角本身（不是差）不需要折，因为映射范围已经限定在±90/±180内。
 */
static float WrapDeg180(float deg)
{
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

/* 选出本模块使用的那个轴的值。YAW首版不用，见头文件。 */
static float AxisValue(const ImuFollow_Attitude *att, uint8_t axis_id)
{
    return (axis_id == (uint8_t)IMU_FOLLOW_AXIS_ROLL) ? att->roll_deg
                                                      : att->pitch_deg;
}

const char *ImuFollow_ExitText(uint8_t reason)
{
    switch ((ImuFollow_ExitReason)reason)
    {
        case IMU_FOLLOW_EXIT_NONE:             return "NONE";
        case IMU_FOLLOW_EXIT_OPERATOR_OFF:     return "OPERATOR OFF";
        case IMU_FOLLOW_EXIT_OPERATOR_STOP:    return "OPERATOR X/STOP ALL";
        case IMU_FOLLOW_EXIT_IMU_NOT_ATTACHED: return "IMU NOT REGISTERED";
        case IMU_FOLLOW_EXIT_IMU_NEVER:        return "NO EULER FRAME EVER";
        case IMU_FOLLOW_EXIT_EULER_STALE:      return "EULER STALE >200ms";
        case IMU_FOLLOW_EXIT_EULER_INVALID:    return "EULER NOT FINITE";
        case IMU_FOLLOW_EXIT_IMU_RANGE:        return "ATTITUDE OUT OF RANGE";
        case IMU_FOLLOW_EXIT_IMU_JUMP:         return "ATTITUDE JUMPED";
        case IMU_FOLLOW_EXIT_OFFLINE:          return "NODE OFFLINE";
        case IMU_FOLLOW_EXIT_FEEDBACK:         return "FEEDBACK STALE";
        case IMU_FOLLOW_EXIT_AXIS_ERROR:       return "AXIS ERROR";
        case IMU_FOLLOW_EXIT_NO_ZERO:          return "NO SOFTWARE ZERO (PRESS Z)";
        case IMU_FOLLOW_EXIT_NOT_POSITION:     return "NOT IN POSITION HOLD";
        case IMU_FOLLOW_EXIT_STOPPED:          return "STOP PENDING";
        case IMU_FOLLOW_EXIT_TORQUE:           return "TORQUE ACTIVE";
        case IMU_FOLLOW_EXIT_ESTOP:            return "EMERGENCY STOP";
        case IMU_FOLLOW_EXIT_HOST_LOST:        return "HOST LOST";
        case IMU_FOLLOW_EXIT_LIMIT:            return "NO ROOM WITHIN LIMITS";
        case IMU_FOLLOW_EXIT_TARGET_REJECTED:  return "TARGET REJECTED";
        case IMU_FOLLOW_EXIT_TX_TIMEOUT:       return "TX FAILED TOO LONG";
        default:                               return "UNKNOWN";
    }
}

static const char *AxisText(uint8_t axis_id)
{
    return (axis_id == (uint8_t)IMU_FOLLOW_AXIS_ROLL) ? "ROLL" : "PITCH";
}

static const char *StateText(uint8_t state)
{
    switch ((ImuFollow_State)state)
    {
        case IMU_FOLLOW_IDLE:    return "IDLE";
        case IMU_FOLLOW_PREVIEW: return "PREVIEW";
        case IMU_FOLLOW_ACTIVE:  return "ACTIVE";
        default:                 return "FAULT";
    }
}

static const char *ResultText(MotorManager_Result result)
{
    switch (result)
    {
        case MOTOR_MGR_ACCEPTED_SENT:      return "ACCEPTED_SENT";
        case MOTOR_MGR_REJECTED_TX_BUSY:   return "TX_BUSY";
        case MOTOR_MGR_REJECTED_TX_ERROR:  return "TX_ERROR";
        case MOTOR_MGR_REJECTED_RANGE:     return "RANGE";
        case MOTOR_MGR_REJECTED_MOVING:    return "MOVING";
        case MOTOR_MGR_REJECTED_NO_ZERO:   return "NO_ZERO";
        case MOTOR_MGR_REJECTED_NEEDS_P:   return "NEEDS_P";
        case MOTOR_MGR_REJECTED_NOT_READY: return "NOT_READY";
        case MOTOR_MGR_REJECTED_OFFLINE:   return "OFFLINE";
        case MOTOR_MGR_REJECTED_ESTOP:     return "ESTOP";
        case MOTOR_MGR_REJECTED_BUSY:      return "BUSY";
        default:                           return "OTHER";
    }
}

/* ------------------------------------------------------------------
 * 参数
 * ------------------------------------------------------------------ */

static void LoadDefaults(ImuFollow_Config *out)
{
    out->gain                = IMU_FOLLOW_DEFAULT_GAIN;
    out->offset_limit_deg    = IMU_FOLLOW_DEFAULT_OFFSET_LIMIT_DEG;
    out->target_rate_deg_s   = IMU_FOLLOW_DEFAULT_RATE_DEG_S;
    out->control_period_ms   = IMU_FOLLOW_DEFAULT_CONTROL_PERIOD_MS;
    out->euler_stale_ms      = IMU_FOLLOW_DEFAULT_STALE_MS;
    out->axis_range_deg      = IMU_FOLLOW_DEFAULT_AXIS_RANGE_DEG;
    out->pitch_guard_deg     = IMU_FOLLOW_DEFAULT_PITCH_GUARD_DEG;
    out->jump_limit_deg      = IMU_FOLLOW_DEFAULT_JUMP_LIMIT_DEG;
    out->feedback_max_age_ms = IMU_FOLLOW_DEFAULT_FEEDBACK_MAX_AGE_MS;
    out->still_deg_s         = IMU_FOLLOW_DEFAULT_STILL_DEG_S;
    out->tx_fail_timeout_ms  = IMU_FOLLOW_DEFAULT_TX_FAIL_TIMEOUT_MS;
    out->deadband_deg        = IMU_FOLLOW_DEFAULT_DEADBAND_DEG;
    out->arm_ms              = IMU_FOLLOW_DEFAULT_ARM_MS;
    out->arm_min_frames      = IMU_FOLLOW_DEFAULT_ARM_MIN_FRAMES;
    out->start_min_frames    = IMU_FOLLOW_DEFAULT_START_MIN_FRAMES;
}

/* 把非法/零值拉回默认。只做基本的健全性检查，不替调用方纠错：
 * 出现0或负数说明调用方漏填了字段，直接按默认值走比留个0在原地强。
 */
static void SanitizeConfig(ImuFollow_Config *c)
{
    ImuFollow_Config def;

    LoadDefaults(&def);

    if (!isfinite(c->gain) || c->gain <= 0.0f) c->gain = def.gain;
    if (!isfinite(c->offset_limit_deg) || c->offset_limit_deg <= 0.0f)
        c->offset_limit_deg = def.offset_limit_deg;
    if (!isfinite(c->target_rate_deg_s) || c->target_rate_deg_s <= 0.0f)
        c->target_rate_deg_s = def.target_rate_deg_s;
    if (c->control_period_ms == 0U) c->control_period_ms = def.control_period_ms;
    if (c->euler_stale_ms == 0U) c->euler_stale_ms = def.euler_stale_ms;
    if (!isfinite(c->axis_range_deg) || c->axis_range_deg <= 0.0f)
        c->axis_range_deg = def.axis_range_deg;
    if (!isfinite(c->pitch_guard_deg) || c->pitch_guard_deg <= 0.0f)
        c->pitch_guard_deg = def.pitch_guard_deg;
    if (!isfinite(c->jump_limit_deg) || c->jump_limit_deg <= 0.0f)
        c->jump_limit_deg = def.jump_limit_deg;
    if (c->feedback_max_age_ms == 0U)
        c->feedback_max_age_ms = def.feedback_max_age_ms;
    if (!isfinite(c->still_deg_s) || c->still_deg_s < 0.0f)
        c->still_deg_s = def.still_deg_s;
    if (c->tx_fail_timeout_ms == 0U)
        c->tx_fail_timeout_ms = def.tx_fail_timeout_ms;
    if (!isfinite(c->deadband_deg) || c->deadband_deg < 0.0f)
        c->deadband_deg = def.deadband_deg;
    if (c->arm_ms == 0U) c->arm_ms = def.arm_ms;
    if (c->arm_min_frames == 0U) c->arm_min_frames = def.arm_min_frames;
    if (c->start_min_frames == 0U) c->start_min_frames = def.start_min_frames;
}

void ImuFollow_Init(const ImuFollow_Config *config,
                    ImuFollow_AttitudeProvider attitude_provider,
                    void *user)
{
    if (config != NULL) cfg = *config;
    else LoadDefaults(&cfg);

    SanitizeConfig(&cfg);

    provider = attitude_provider;
    provider_user = user;

    memset(&st, 0, sizeof(st));
    st.state = (uint8_t)IMU_FOLLOW_IDLE;
    st.node_id = 0U;
    st.direction = 1;

    armed = 0U;
    imu_prev_valid = 0U;
    busy_active = 0U;
    host_lost_flag = 0U;
    motor_angle_valid = 0U;
    start_tick = HAL_GetTick();
    control_tick = start_tick;
    print_tick = start_tick;
}

void ImuFollow_SetOutput(ImuFollow_Output sink)
{
    output = sink;
}

/* ------------------------------------------------------------------
 * 读取与判据
 * ------------------------------------------------------------------ */

/* 取姿态和电机状态。
 *
 * 两条来源都必须可用才算读到：姿态来自注入的provider（可能未接入），
 * 电机状态来自管理层（节点可能被删掉）。任一失败都返回0，
 * 调用方按"停"处理——**拿不到状态的时候，唯一安全的动作是不动**。
 */
static uint8_t ReadAll(ImuFollow_Attitude *att, MotorManager_Status *motor)
{
    if (provider == NULL || att == NULL || motor == NULL) return 0U;

    memset(att, 0, sizeof(*att));
    if (provider(att, provider_user) == 0U) return 0U;

    if (MotorManager_GetStatus(st.node_id, motor) != MOTOR_MGR_ACCEPTED)
        return 0U;

    return 1U;
}

/* "这个状态还能不能跟下去"的**唯一**判据。
 *
 * START的前置检查和每周期的退出检查用的是同一个函数，这一点是刻意的：
 * 两处各写一套的话，迟早会出现"START放过了、跑起来第一拍就退出"
 * 这种自相矛盾的行为，而现场完全看不出是哪一边错了。
 *
 * 返回IMU_FOLLOW_EXIT_NONE表示可以继续。
 *
 * 检查顺序不是随便排的：越靠前的条件在故障时越可能同时成立，
 * 而操作者需要看到的是**最该先处理的那一条**。急停排第一，
 * 是因为急停期间"停止未确认""没有零点""不在闭环"几乎必然也成立，
 * 报哪一条都不会指向真正的动作。
 */
static uint8_t CheckFollowable(const ImuFollow_Attitude *att,
                               const MotorManager_Status *m)
{
    uint32_t now = HAL_GetTick();

    if (MotorManager_IsEmergencyStopped() != 0U)
        return IMU_FOLLOW_EXIT_ESTOP;

    if (host_lost_flag != 0U)
        return IMU_FOLLOW_EXIT_HOST_LOST;

    /* 停止流程在跑，或上一次停止没被确认：这时候再发目标等于
     * 和停止流程对着干，而且管理层本来也会拒绝 */
    if (m->stop_pending != 0U || m->stop_failed != 0U)
        return IMU_FOLLOW_EXIT_STOPPED;

    /* 该节点上有力矩在下发。位置目标那一帧和力矩前馈共用0x0C，
     * 这时改位置会把前馈抹成0，两边对"现在有没有出力"记的答案就不一样了。 */
    if (m->torque_phase != (uint8_t)MOTOR_MGR_TORQUE_NONE)
        return IMU_FOLLOW_EXIT_TORQUE;

    if (m->start_pending != 0U)
        return IMU_FOLLOW_EXIT_NOT_POSITION;

    if (m->online == 0U)
        return IMU_FOLLOW_EXIT_OFFLINE;

    if (m->axis_error != 0U)
        return IMU_FOLLOW_EXIT_AXIS_ERROR;

    /* 反馈的判据比管理层更紧：管理层那套(500ms)是"这条反馈还算不算有效"，
     * 控制要的是"我愿不愿意拿它当依据"。两者差的那200ms里，
     * 电机可能已经被人推动了而我们还在按旧角度算目标。 */
    if (m->feedback_fresh == 0U ||
        (uint32_t)(now - m->feedback_tick) > cfg.feedback_max_age_ms ||
        !isfinite(m->angle_deg))
    {
        return IMU_FOLLOW_EXIT_FEEDBACK;
    }

    if (m->zero_valid == 0U)
        return IMU_FOLLOW_EXIT_NO_ZERO;

    /* 位置保持中且已闭环。注意这里要的是axis_state == CLOSED_LOOP，
     * 不是IDLE——"停在IDLE"和"位置环顶着目标"是两种完全不同的状态：
     * 前者发位置目标会被管理层拒掉，后者才是这一轮要跟的东西。 */
    if (m->run_requested == 0U ||
        m->axis_state != STW_STATE_CLOSED_LOOP)
    {
        return IMU_FOLLOW_EXIT_NOT_POSITION;
    }

    if (att->attached == 0U)
        return IMU_FOLLOW_EXIT_IMU_NOT_ATTACHED;

    if (att->received == 0U || att->age_ms == UINT32_MAX)
        return IMU_FOLLOW_EXIT_IMU_NEVER;

    if (att->age_ms > cfg.euler_stale_ms)
        return IMU_FOLLOW_EXIT_EULER_STALE;

    float value = AxisValue(att, st.axis);

    /* 非有限值最先查：NaN参与的比较全是false，混在后面会被一路放过，
     * 最后变成一个NaN的电机目标——那会被管理层当非法参数拒掉，
     * 报出来的原因是"参数非法"，完全指不到IMU头上。 */
    if (!isfinite(value) || !isfinite(att->pitch_deg))
        return IMU_FOLLOW_EXIT_EULER_INVALID;

    /* pitch的硬保护先于选轴范围：跟roll的时候pitch到90°附近，
     * roll本身就没有定义了，那时候"roll还在±60内"说明不了任何事。 */
    if (fabsf(att->pitch_deg) > cfg.pitch_guard_deg)
        return IMU_FOLLOW_EXIT_IMU_RANGE;

    if (fabsf(value) > cfg.axis_range_deg)
        return IMU_FOLLOW_EXIT_IMU_RANGE;

    return IMU_FOLLOW_EXIT_NONE;
}

/* ------------------------------------------------------------------
 * 启停
 * ------------------------------------------------------------------ */

/* 取消跟随。
 *
 * request_stop控制要不要对受控电机登记停止流程：
 *   内部退出（异常）→ 要。异常退出的语义就是"这事不干了，把它停下来"，
 *     而且这一轮是台架演示，停下来永远比继续动安全。
 *   操作者自己发的X/STOP ALL → 不要。调用方正在发那条停止请求，
 *     再由这里发一条只是同一件事做两遍。
 *
 * 无论哪种，**都不代表电机已经停了**。这里发的是"请求停止"，
 * 真正停没停要看IDLE_CONFIRMED。输出里必须把这两件事分开说。
 */
static void StopFollowing(uint8_t reason, uint8_t request_stop)
{
    uint8_t was_active = (st.state == (uint8_t)IMU_FOLLOW_ACTIVE) ? 1U : 0U;

    /* 操作者主动收手不是故障。分开记，STATUS上才看得出
     * "它跟丢了"和"我关掉了"是两回事。 */
    if (reason == IMU_FOLLOW_EXIT_OPERATOR_OFF ||
        reason == IMU_FOLLOW_EXIT_OPERATOR_STOP)
    {
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
    }
    else
    {
        st.state = (uint8_t)IMU_FOLLOW_FAULT;
    }

    st.exit_reason = reason;
    armed = 0U;
    imu_prev_valid = 0U;
    busy_active = 0U;

    Printf("FOLLOW STOPPED: %s\r\n", ImuFollow_ExitText(reason));

    if (request_stop != 0U && was_active != 0U)
    {
        (void)MotorManager_RequestStop(st.node_id);
        st.stop_requested = 1U;
        Printf("FOLLOW REQUESTED STOP FOR NODE %u -- THIS IS NOT IDLE YET, "
               "CHECK STATUS %u\r\n",
               (unsigned int)st.node_id, (unsigned int)st.node_id);
    }
}

void ImuFollow_NotifyExternalStop(void)
{
    if (st.state != (uint8_t)IMU_FOLLOW_ACTIVE &&
        st.state != (uint8_t)IMU_FOLLOW_PREVIEW)
    {
        return;
    }

    /* 只取消跟随，不重复请求停止：调用方正在做这件事 */
    StopFollowing(IMU_FOLLOW_EXIT_OPERATOR_STOP, 0U);
}

void ImuFollow_NotifyHostLost(void)
{
    host_lost_flag = 1U;
}

/* ------------------------------------------------------------------
 * 打印
 * ------------------------------------------------------------------ */

static void PrintUsage(void)
{
    Print("FORMAT: FOLLOW PREVIEW <ID> <PITCH|ROLL> <+1|-1>\r\n"
          "        FOLLOW START   <ID> <PITCH|ROLL> <+1|-1>\r\n"
          "        FOLLOW STATUS / FOLLOW OFF\r\n");
}

/* 完整状态。区分三件事，这三件事现场经常被混为一谈：
 *   calc      这一周期算出来的目标（限幅限速之后）
 *   last_sent **最近一次真的写进CAN帧**的目标
 *   motor     驱动器反馈回来的实际角度
 * 三者不一致是正常的：calc和last_sent之间隔着发送队列，
 * last_sent和motor之间隔着驱动器和机械。
 */
static void PrintStatusDetail(void)
{
    Printf("FOLLOW state=%s node=%u axis=%s dir=%+d gain=%.2f "
           "limit=+/-%.1fdeg rate=%.1fdeg/s\r\n",
           StateText(st.state), (unsigned int)st.node_id,
           AxisText(st.axis), (int)st.direction,
           (double)cfg.gain, (double)cfg.offset_limit_deg,
           (double)cfg.target_rate_deg_s);

    if (st.imu_age_ms == UINT32_MAX)
        Print("FOLLOW IMU age=-- seq=? (NEVER RECEIVED)\r\n");
    else
        Printf("FOLLOW IMU age=%lums seq=%lu rel=%+.2fdeg now=%+.2fdeg\r\n",
               (unsigned long)st.imu_age_ms, (unsigned long)st.imu_seq,
               (double)st.imu_rel_deg, (double)st.imu_now_deg);

    if (motor_angle_valid != 0U)
        Printf("FOLLOW ANGLE ref=%+.2f motor=%+.2fdeg\r\n",
               (double)st.motor_ref_deg, (double)motor_angle_deg);
    else
        Printf("FOLLOW ANGLE ref=%+.2f motor=NO FEEDBACK\r\n",
               (double)st.motor_ref_deg);

    Printf("FOLLOW TARGET calc=%+.2f last_sent=%+.2fdeg\r\n",
           (double)st.target_calc_deg, (double)st.last_sent_deg);

    Printf("FOLLOW LIMIT window=[%+.2f,%+.2f] abs=[%+.2f,%+.2f]deg\r\n",
           (double)(st.motor_ref_deg - cfg.offset_limit_deg),
           (double)(st.motor_ref_deg + cfg.offset_limit_deg),
           (double)node_cfg.min_angle_deg, (double)node_cfg.max_angle_deg);

    Printf("FOLLOW TX sent=%lu busy=%lu rejected=%lu last=%s\r\n",
           (unsigned long)st.sent_frames, (unsigned long)st.busy_frames,
           (unsigned long)st.reject_frames, ResultText((MotorManager_Result)st.last_result));

    Printf("FOLLOW exit=%s stop_requested=%u\r\n",
           ImuFollow_ExitText(st.exit_reason),
           (unsigned int)st.stop_requested);
}

/* 跟随中每200ms那一条。只留最要紧的几个数：跟丢了要一眼看出来，
 * 至于计数器那是STATUS的事。 */
static void PrintRunningLine(void)
{
    if (motor_angle_valid != 0U)
        Printf("FOLLOW %s IMU=%+.2f rel=%+.2f deg target=%+.2f motor=%+.2f "
               "age=%lums\r\n",
               StateText(st.state), (double)st.imu_now_deg,
               (double)st.imu_rel_deg, (double)st.target_calc_deg,
               (double)motor_angle_deg, (unsigned long)st.imu_age_ms);
    else
        Printf("FOLLOW %s IMU=%+.2f rel=%+.2f deg target=%+.2f motor=N/A "
               "age=%lums\r\n",
               StateText(st.state), (double)st.imu_now_deg,
               (double)st.imu_rel_deg, (double)st.target_calc_deg,
               (unsigned long)st.imu_age_ms);
}

/* ------------------------------------------------------------------
 * 命令解析
 * ------------------------------------------------------------------ */

static char *SplitWord(char *args, char **rest)
{
    while (isspace((unsigned char)*args)) args++;

    char *word = args;
    while (*args != '\0' && !isspace((unsigned char)*args)) args++;
    if (*args != '\0') *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

    *rest = args;
    return word;
}

static uint8_t ParseNode(char **cursor, uint8_t *out)
{
    char *end;

    errno = 0;
    long id = strtol(*cursor, &end, 10);
    if (end == *cursor || errno != 0 || id < 0 || id > 63 ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        Print("FOLLOW: INVALID NODE ID\r\n");
        return 0U;
    }
    while (isspace((unsigned char)*end)) end++;
    *cursor = end;

    if (MotorManager_IsNodeConfigured((uint8_t)id) == 0U)
    {
        Print("FOLLOW: NODE NOT CONFIGURED\r\n");
        return 0U;
    }

    *out = (uint8_t)id;
    return 1U;
}

/* 大小写不敏感的词比较。串口上打小写是常事，为此废掉一条命令不值得。 */
static uint8_t WordEqual(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0')
    {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return 0U;
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0') ? 1U : 0U;
}

static uint8_t ParseAxis(char **cursor, uint8_t *out)
{
    char *rest;
    char *word = SplitWord(*cursor, &rest);

    if (WordEqual(word, "PITCH")) *out = (uint8_t)IMU_FOLLOW_AXIS_PITCH;
    else if (WordEqual(word, "ROLL")) *out = (uint8_t)IMU_FOLLOW_AXIS_ROLL;
    else
    {
        /* YAW单独提示：它是刻意不做的，不是漏了 */
        if (WordEqual(word, "YAW"))
            Print("FOLLOW: YAW NOT USED IN THIS VERSION (PITCH OR ROLL)\r\n");
        else
            Print("FOLLOW: AXIS MUST BE PITCH OR ROLL\r\n");
        return 0U;
    }

    *cursor = rest;
    return 1U;
}

static uint8_t ParseDirection(char **cursor, int8_t *out)
{
    char *rest;
    char *word = SplitWord(*cursor, &rest);

    if (strcmp(word, "1") == 0) *out = 1;
    else if (strcmp(word, "-1") == 0) *out = -1;
    else
    {
        Print("FOLLOW: DIRECTION MUST BE +1 OR -1\r\n");
        return 0U;
    }

    *cursor = rest;
    return 1U;
}

/* ------------------------------------------------------------------
 * 启用
 * ------------------------------------------------------------------ */

static void HandleStart(uint8_t preview, char *args)
{
    uint8_t node = 0U;
    uint8_t axis_id = 0U;
    int8_t dir = 1;

    if (provider == NULL)
    {
        Print("FOLLOW: NO ATTITUDE SOURCE WIRED (NOTHING TO FOLLOW)\r\n");
        return;
    }

    if (ParseNode(&args, &node) == 0U) return;
    if (ParseAxis(&args, &axis_id) == 0U) return;
    if (ParseDirection(&args, &dir) == 0U) return;
    if (*args != '\0') { PrintUsage(); return; }

    if (MotorManager_GetNodeConfig(node, &node_cfg) != MOTOR_MGR_ACCEPTED)
    {
        Print("FOLLOW: NODE CONFIG UNAVAILABLE\r\n");
        return;
    }

    /* 先落到状态里，下面的检查和打印都要用它 */
    st.node_id = node;
    st.axis = axis_id;
    st.direction = dir;

    ImuFollow_Attitude att;
    MotorManager_Status m;
    memset(&att, 0, sizeof(att));
    memset(&m, 0, sizeof(m));

    uint8_t have_att = (provider(&att, provider_user) != 0U);
    uint8_t have_motor =
        (MotorManager_GetStatus(node, &m) == MOTOR_MGR_ACCEPTED) ? 1U : 0U;

    if (have_att == 0U)
    {
        Print("FOLLOW REJECTED: IMU NOT REGISTERED\r\n");
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_IMU_NOT_ATTACHED;
        return;
    }

    /* "近期持续收到有效欧拉角"这条判据落在两处，缺一不可：
     *   frames >= start_min_frames  证明这是个数据流，不是偶然一帧；
     *   age <= 200ms                证明它现在还在流。
     * 只看age的话，一帧刚到就打START也能过；只看frames的话，
     * 一个已经断了半分钟的姿态流照样过。 */
    if (att.attached == 0U)
    {
        Print("FOLLOW REJECTED: IMU NOT REGISTERED\r\n");
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_IMU_NOT_ATTACHED;
        return;
    }
    if (att.received == 0U || att.age_ms == UINT32_MAX)
    {
        Print("FOLLOW REJECTED: NO EULER FRAME RECEIVED YET\r\n");
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_IMU_NEVER;
        return;
    }
    if (att.age_ms > cfg.euler_stale_ms)
    {
        Printf("FOLLOW REJECTED: EULER STALE (%lums > %lums)\r\n",
               (unsigned long)att.age_ms, (unsigned long)cfg.euler_stale_ms);
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_EULER_STALE;
        return;
    }
    if (att.frames < cfg.start_min_frames)
    {
        Printf("FOLLOW REJECTED: EULER STREAM TOO SHORT (%lu < %lu FRAMES; "
               "WAIT FOR A STEADY STREAM, DO NOT TRUST A SINGLE FRAME)\r\n",
               (unsigned long)att.frames, (unsigned long)cfg.start_min_frames);
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_IMU_NEVER;
        return;
    }

    st.imu_now_deg = AxisValue(&att, axis_id);
    st.imu_age_ms = att.age_ms;
    st.imu_seq = att.seq;

    motor_angle_valid = 0U;
    if (have_motor != 0U)
    {
        motor_angle_deg = m.angle_deg;
        motor_angle_valid = (m.feedback_valid != 0U && isfinite(m.angle_deg)) ? 1U : 0U;
        st.motor_feedback_tick = m.feedback_tick;
    }

    /* ---- PREVIEW：只算不发 ---- */
    if (preview != 0U)
    {
        /* PREVIEW刻意不要求Z/P/闭环：它的用途正是在动电机**之前**
         * 先把轴向、增益、符号看一遍。要求先P就等于要求先动一次电机，
         * 那就失去了"先确认再动"的意义。
         */
        st.imu_ref_deg = st.imu_now_deg;
        st.motor_ref_deg = (motor_angle_valid != 0U) ? motor_angle_deg : 0.0f;
        st.imu_rel_deg = 0.0f;
        st.target_calc_deg = st.motor_ref_deg;
        st.last_sent_deg = st.motor_ref_deg;
        st.exit_reason = IMU_FOLLOW_EXIT_NONE;
        st.state = (uint8_t)IMU_FOLLOW_PREVIEW;
        armed = 0U;
        imu_prev_deg = st.imu_now_deg;
        imu_prev_valid = 1U;
        control_tick = HAL_GetTick();
        print_tick = control_tick;

        Printf("FOLLOW PREVIEW node=%u axis=%s dir=%+d ref_imu=%+.2f "
               "ref_motor=%+.2f deg -- NO MOTOR FRAME WILL BE SENT\r\n",
               (unsigned int)node, AxisText(axis_id), (int)dir,
               (double)st.imu_ref_deg, (double)st.motor_ref_deg);
        return;
    }

    /* ---- START：真正会发目标 ---- */
    if (have_motor == 0U)
    {
        Print("FOLLOW REJECTED: NODE STATUS UNAVAILABLE\r\n");
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        return;
    }

    /* 这里用和运行期完全相同的判据。START放过了、跑起来第一拍就退出，
     * 是最难查的一种行为，所以两处共用一个函数。 */
    uint8_t reason = CheckFollowable(&att, &m);
    if (reason != IMU_FOLLOW_EXIT_NONE)
    {
        Printf("FOLLOW REJECTED: %s\r\n", ImuFollow_ExitText(reason));
        Print("  (NEED: Z <ID>, P <ID>, WAIT FOR POSITION READY, THEN START)\r\n");
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = reason;
        return;
    }

    /* 停稳检查。**只在"从没跟的状态启用"时做**：
     * 跟随中途重新START时，电机可能正被跟随自己驱动着，
     * 拿"它在动"去拒绝这条路径就把重新定基准堵死了。
     *
     * 它刻意**不放进CheckFollowable**：那个函数每20ms跑一次，
     * 而跟随跑起来之后目标本来就在动，放进去等于自己把自己掐掉。
     * "启用时刻"和"运行期间"要查的条件本来就不是同一套。
     */
    if (st.state != (uint8_t)IMU_FOLLOW_ACTIVE &&
        isfinite(m.output_velocity_deg_s) &&
        fabsf(m.output_velocity_deg_s) > cfg.still_deg_s)
    {
        Printf("FOLLOW REJECTED: MOTOR STILL MOVING (%.2f deg/s > %.2f); "
               "LET THE LAST TARGET FINISH FIRST\r\n",
               (double)m.output_velocity_deg_s, (double)cfg.still_deg_s);
        st.state = (uint8_t)IMU_FOLLOW_IDLE;
        st.exit_reason = IMU_FOLLOW_EXIT_NOT_POSITION;
        return;
    }

    /* 参考值**不在这里**捕获，见Process里那段武装窗口的说明 */
    st.state = (uint8_t)IMU_FOLLOW_ACTIVE;
    st.exit_reason = IMU_FOLLOW_EXIT_NONE;
    st.stop_requested = 0U;
    st.control_ticks = 0U;
    st.sent_frames = 0U;
    st.busy_frames = 0U;
    st.reject_frames = 0U;
    st.last_result = (uint8_t)MOTOR_MGR_ACCEPTED;
    st.imu_rel_deg = 0.0f;
    st.target_calc_deg = 0.0f;
    st.last_sent_deg = 0.0f;

    armed = 0U;
    arm_start_seq = att.seq;
    imu_prev_deg = AxisValue(&att, axis_id);
    imu_prev_valid = 1U;
    busy_active = 0U;
    host_lost_flag = 0U;
    start_tick = HAL_GetTick();
    control_tick = start_tick;
    print_tick = start_tick;

    Printf("FOLLOW START node=%u axis=%s dir=%+d gain=%.2f limit=+/-%.1f "
           "rate=%.1fdeg/s\r\n",
           (unsigned int)node, AxisText(axis_id), (int)dir,
           (double)cfg.gain, (double)cfg.offset_limit_deg,
           (double)cfg.target_rate_deg_s);
    Printf("  ARMING %lums: WAITING FOR A STEADY EULER STREAM BEFORE THE "
           "FIRST TARGET\r\n",
           (unsigned long)cfg.arm_ms);
    Print("  MOVE THE IMU GENTLY. FOLLOW OFF OR X <ID> STOPS IT.\r\n");
}

/* ------------------------------------------------------------------
 * 命令入口
 * ------------------------------------------------------------------ */

void ImuFollow_HandleCommand(char *args)
{
    char *rest;
    char *word = SplitWord(args, &rest);

    if (*word == '\0')
    {
        PrintUsage();
        return;
    }

    if (WordEqual(word, "STATUS"))
    {
        if (*rest != '\0') { PrintUsage(); return; }
        PrintStatusDetail();
        return;
    }

    if (WordEqual(word, "OFF"))
    {
        if (*rest != '\0') { PrintUsage(); return; }

        if (st.state == (uint8_t)IMU_FOLLOW_IDLE &&
            st.exit_reason == IMU_FOLLOW_EXIT_NONE)
        {
            Print("FOLLOW ALREADY OFF\r\n");
            return;
        }

        /* 已经在FAULT里的：停止请求在故障退出那一刻就发过了，
         * 这里只清锁存的原因，不重复发。
         */
        StopFollowing(IMU_FOLLOW_EXIT_OPERATOR_OFF, 0U);
        Print("FOLLOW OFF (NO RESTART UNTIL YOU SEND FOLLOW START AGAIN)\r\n");
        return;
    }

    if (WordEqual(word, "PREVIEW"))
    {
        HandleStart(1U, rest);
        return;
    }

    if (WordEqual(word, "START"))
    {
        HandleStart(0U, rest);
        return;
    }

    PrintUsage();
}

/* ------------------------------------------------------------------
 * 主循环
 * ------------------------------------------------------------------ */

/* PREVIEW的这一拍：只读、只算、只打印，**一帧都不发**。 */
static void ProcessPreview(void)
{
    ImuFollow_Attitude att;
    MotorManager_Status m;

    memset(&att, 0, sizeof(att));
    memset(&m, 0, sizeof(m));

    if (provider(&att, provider_user) == 0U || att.attached == 0U)
    {
        Print("FOLLOW PREVIEW BLOCKED: IMU NOT REGISTERED\r\n");
        return;
    }

    /* PREVIEW里失鲜只提示、不退出：它不发帧，没有"停"这回事，
     * 退出反而要操作者重新输一遍参数。 */
    const char *blocked = NULL;

    if (att.received == 0U || att.age_ms == UINT32_MAX)
        blocked = "NO EULER FRAME YET";
    else if (att.age_ms > cfg.euler_stale_ms)
        blocked = "EULER STALE";

    if (MotorManager_GetStatus(st.node_id, &m) == MOTOR_MGR_ACCEPTED)
    {
        motor_angle_valid =
            (m.feedback_valid != 0U && isfinite(m.angle_deg)) ? 1U : 0U;
        if (motor_angle_valid != 0U) motor_angle_deg = m.angle_deg;
    }
    else
    {
        motor_angle_valid = 0U;
    }

    if (blocked != NULL)
    {
        Printf("FOLLOW PREVIEW node=%u %s\r\n", (unsigned int)st.node_id,
               blocked);
        return;
    }

    float value = AxisValue(&att, st.axis);
    st.imu_now_deg = value;
    st.imu_age_ms = att.age_ms;
    st.imu_seq = att.seq;

    if (!isfinite(value) || !isfinite(att.pitch_deg))
    {
        Printf("FOLLOW PREVIEW node=%u EULER NOT FINITE\r\n",
               (unsigned int)st.node_id);
        return;
    }

    float rel = WrapDeg180(value - st.imu_ref_deg);
    st.imu_rel_deg = rel;

    /* 这里算的是**没有限速和死区**的裸目标，另外把限幅结果一起打出来。
     * 明天确认轴向和增益时，需要看到的正是"动多少IMU → 目标动多少"，
     * 限速会把这个关系糊掉（手快的时候跟不上一一对应）。
     */
    float raw = st.motor_ref_deg + (float)st.direction * cfg.gain * rel;

    float low = st.motor_ref_deg - cfg.offset_limit_deg;
    float high = st.motor_ref_deg + cfg.offset_limit_deg;
    if (low < node_cfg.min_angle_deg) low = node_cfg.min_angle_deg;
    if (high > node_cfg.max_angle_deg) high = node_cfg.max_angle_deg;
    if (low > high) low = high;

    float limited = raw;
    if (limited < low) limited = low;
    if (limited > high) limited = high;

    st.target_calc_deg = limited;

    if (motor_angle_valid != 0U)
        Printf("FOLLOW PREVIEW node=%u %s=%+.2f rel=%+.2f deg raw=%+.2f "
               "clamped=%+.2f window=[%+.2f,%+.2f] motor=%+.2f\r\n",
               (unsigned int)st.node_id, AxisText(st.axis), (double)value,
               (double)rel, (double)raw, (double)limited,
               (double)low, (double)high, (double)motor_angle_deg);
    else
        Printf("FOLLOW PREVIEW node=%u %s=%+.2f rel=%+.2f deg raw=%+.2f "
               "clamped=%+.2f window=[%+.2f,%+.2f] motor=N/A\r\n",
               (unsigned int)st.node_id, AxisText(st.axis), (double)value,
               (double)rel, (double)raw, (double)limited,
               (double)low, (double)high);
}

/* 跟随中的一拍。 */
static void ProcessActive(uint32_t now, uint32_t dt)
{
    ImuFollow_Attitude att;
    MotorManager_Status m;

    if (ReadAll(&att, &m) == 0U)
    {
        StopFollowing(IMU_FOLLOW_EXIT_NOT_POSITION, 1U);
        return;
    }

    st.imu_age_ms = att.age_ms;
    st.imu_seq = att.seq;
    st.motor_feedback_tick = m.feedback_tick;
    motor_angle_valid = (m.feedback_valid != 0U && isfinite(m.angle_deg)) ? 1U : 0U;
    if (motor_angle_valid != 0U) motor_angle_deg = m.angle_deg;

    uint8_t reason = CheckFollowable(&att, &m);
    if (reason != IMU_FOLLOW_EXIT_NONE)
    {
        StopFollowing(reason, 1U);
        return;
    }

    /* ---- 武装窗口 ----
     *
     * 参考值**在这里**捕获，不是在START命令那一刻。差别很实在：
     * 命令回来的瞬间可能刚好卡在两帧之间，而"参考姿态"必须是
     * 一个真的从总线上收到过的值。等到确实看见 arm_min_frames 个
     * 新帧再定参考，这一步就把"偶然一帧"彻底排除了。
     *
     * 顺序上也只能这样：先确认流是活的，再定基准，然后才开始算目标。
     * 反过来的话，基准可能来自一帧之后再没出现过的数据。
     */
    if (armed == 0U)
    {
        if (att.seq < arm_start_seq + cfg.arm_min_frames)
        {
            if ((uint32_t)(now - start_tick) >= cfg.arm_ms)
            {
                /* 等了整个武装窗口还没看到新帧，说明"持续收到"不成立 */
                StopFollowing(IMU_FOLLOW_EXIT_EULER_STALE, 1U);
            }
            return;
        }

        armed = 1U;
        st.imu_ref_deg = AxisValue(&att, st.axis);
        st.motor_ref_deg = m.angle_deg;
        /* 限速的起点是电机当前角度：第一个目标就是"待在原地"，
         * 所以START**没有目标跳变**，哪怕电机的绝对角度是20°、
         * IMU的绝对姿态是-70°，也一样。
         */
        st.last_sent_deg = m.angle_deg;
        st.target_calc_deg = m.angle_deg;
        st.imu_now_deg = st.imu_ref_deg;
        st.imu_rel_deg = 0.0f;
        imu_prev_deg = st.imu_ref_deg;
        imu_prev_valid = 1U;
        busy_active = 0U;

        Printf("FOLLOW ARMED: IMU_REF=%+.2f MOTOR_REF=%+.2f deg "
               "(TARGET STARTS HERE, NO JUMP)\r\n",
               (double)st.imu_ref_deg, (double)st.motor_ref_deg);
        return;
    }

    float value = AxisValue(&att, st.axis);
    st.imu_now_deg = value;

    /* 跳变判定用"相邻两个控制周期"的差，不是和参考比：
     * 和参考比的话，缓慢走过的20°和一步跳过去的20°完全一样，
     * 而这两种情况要做的处理天差地别。
     */
    if (imu_prev_valid != 0U)
    {
        float step = WrapDeg180(value - imu_prev_deg);
        if (fabsf(step) > cfg.jump_limit_deg)
        {
            StopFollowing(IMU_FOLLOW_EXIT_IMU_JUMP, 1U);
            return;
        }
    }
    imu_prev_deg = value;
    imu_prev_valid = 1U;

    float rel = WrapDeg180(value - st.imu_ref_deg);
    st.imu_rel_deg = rel;

    float desired = st.motor_ref_deg + (float)st.direction * cfg.gain * rel;

    /* ---- 限幅：偏移上限与绝对限位**取交集** ----
     * 两个边界都必须真的生效：
     *   只用偏移上限 → 电机在靠近±45°时会越过程序限位；
     *   只用绝对限位   → 关节会在整个量程里跟着手跑，比这一轮想要的幅度大得多。
     * 交集用"先各自算再取严"实现，不写成两个独立的if——
     * 两个独立if在参考点本身贴边时会算出low > high，那是个空的区间。
     */
    float low = st.motor_ref_deg - cfg.offset_limit_deg;
    float high = st.motor_ref_deg + cfg.offset_limit_deg;
    if (low < node_cfg.min_angle_deg) low = node_cfg.min_angle_deg;
    if (high > node_cfg.max_angle_deg) high = node_cfg.max_angle_deg;

    if (low > high)
    {
        /* 参考点本身就在绝对限位外，窗口是空的，怎么限都是错的 */
        StopFollowing(IMU_FOLLOW_EXIT_LIMIT, 1U);
        return;
    }

    if (desired < low) desired = low;
    if (desired > high) desired = high;

    /* ---- 限速 ----
     * 起点是**最近一次真的入队的目标**，不是上一次算出来的目标。
     * 这个区别就是"队列满时不积压"的全部秘密：
     * 发送失败时last_sent不动，下一个周期从它出发再走一步，
     * 于是恢复发送时最多也只走了一步的量，不会把这几拍攒下的
     * 角度一次性补出去。
     */
    float dt_s = (float)dt / 1000.0f;
    float dt_cap_s = (float)IMU_FOLLOW_MAX_DT_MS / 1000.0f;
    if (dt_s > dt_cap_s) dt_s = dt_cap_s;

    float max_step = cfg.target_rate_deg_s * dt_s;
    float delta = desired - st.last_sent_deg;

    if (delta > max_step) desired = st.last_sent_deg + max_step;
    else if (delta < -max_step) desired = st.last_sent_deg - max_step;

    st.target_calc_deg = desired;
    st.control_ticks++;

    /* 死区：手不动的时候不必每20ms往总线上丢一条一模一样的目标 */
    if (fabsf(desired - st.last_sent_deg) < cfg.deadband_deg) return;

    MotorManager_Result result = MotorManager_SetPosition(st.node_id, desired);
    st.last_result = (uint8_t)result;

    if (result == MOTOR_MGR_ACCEPTED_SENT)
    {
        /* 只有真的入队了才推进限速基准 */
        st.last_sent_deg = desired;
        st.sent_frames++;
        busy_active = 0U;
        return;
    }

    if (result == MOTOR_MGR_REJECTED_TX_BUSY)
    {
        /* 队列满。**不重试、不排队、不补发**：下一个周期直接从当前姿态
         * 重算一个目标，中间那几拍的姿态轨迹就此丢掉——丢掉是对的，
         * 补发一段过时的轨迹等于让电机去追一个操作者已经不在的位置。
         */
        st.busy_frames++;
        if (busy_active == 0U)
        {
            busy_active = 1U;
            busy_since = now;
        }
        if ((uint32_t)(now - busy_since) >= cfg.tx_fail_timeout_ms)
        {
            StopFollowing(IMU_FOLLOW_EXIT_TX_TIMEOUT, 1U);
        }
        return;
    }

    /* 走到这里说明拒绝原因是我们没预料到的：CheckFollowable刚查过一遍，
     * 能想到的条件它都覆盖了。留着不动等于带着一个未知状态继续发目标，
     * 所以直接退出并把返回码原样报出去。
     */
    st.reject_frames++;
    Printf("FOLLOW: UNEXPECTED TARGET RESULT %s\r\n", ResultText(result));
    StopFollowing(IMU_FOLLOW_EXIT_TARGET_REJECTED, 1U);
}

void ImuFollow_Process(void)
{
    /* 没在跑就直接返回。IDLE和FAULT都不推进任何东西——
     * 尤其是FAULT：退出之后**一帧都不许再发**，这是这一轮的硬要求，
     * 所以它连"读一下姿态"都不做。
     */
    if (st.state != (uint8_t)IMU_FOLLOW_ACTIVE &&
        st.state != (uint8_t)IMU_FOLLOW_PREVIEW)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - control_tick) < cfg.control_period_ms) return;

    uint32_t dt = (uint32_t)(now - control_tick);
    control_tick = now;

    if (st.state == (uint8_t)IMU_FOLLOW_PREVIEW)
    {
        if ((uint32_t)(now - print_tick) < IMU_FOLLOW_PRINT_PERIOD_MS) return;
        print_tick = now;
        ProcessPreview();
        return;
    }

    ProcessActive(now, dt);

    /* 上面这一拍可能已经把它停掉了，所以重新判一次状态再打印——
     * 否则退出原因那一行后面会紧跟一条"跟随中"的读数，看着像还在跑。 */
    if (st.state == (uint8_t)IMU_FOLLOW_ACTIVE &&
        (uint32_t)(now - print_tick) >= IMU_FOLLOW_PRINT_PERIOD_MS)
    {
        print_tick = now;
        PrintRunningLine();
    }
}

uint8_t ImuFollow_IsActive(void)
{
    return (st.state == (uint8_t)IMU_FOLLOW_ACTIVE) ? 1U : 0U;
}

uint8_t ImuFollow_IsEngaged(void)
{
    return (st.state == (uint8_t)IMU_FOLLOW_ACTIVE ||
            st.state == (uint8_t)IMU_FOLLOW_PREVIEW) ? 1U : 0U;
}

uint8_t ImuFollow_ControlledNode(void)
{
    if (st.state != (uint8_t)IMU_FOLLOW_ACTIVE) return 0xFFU;
    return st.node_id;
}

void ImuFollow_GetStatus(ImuFollow_Status *out)
{
    if (out == NULL) return;

    *out = st;
    out->motor_feedback_tick = st.motor_feedback_tick;
}
