#include "motor_manager.h"
#include "stw_motor.h"
#include "bsp_can.h"
#include <math.h>
#include <string.h>

#define HEARTBEAT_TIMEOUT_MS  1000U
#define FEEDBACK_TIMEOUT_MS   500U

/* 软件认为电机已经停稳的速度阈值，单位：电机轴转/秒 */
#define MOTOR_STOPPED_REV_S   0.02f

/* 到位判定的角度容差，单位：输出轴角度（度）。
 *
 * 和上面那个转速阈值是**两件不同的事，不能互相顶替**：MOTOR_STOPPED_REV_S
 * 回答"停没停稳"，这个回答"停在没停在地方上"。电机完全可能停稳了、
 * 却停在离目标好几度的地方——背隙、堵转、目标被限位夹住都会这样。
 *
 * 编码器分辨率不是这里的瓶颈：减速比8时14位编码器折到输出轴约0.003度，
 * 真正卡住的是背隙和控制误差。
 */
#define ARRIVE_TOLERANCE_DEG  1.0f

/* 判定"离开"的容差，比到位容差宽0.5度。
 *
 * 到位和离开用同一个阈值必然抖：关节顶着负载停在容差边缘时，反馈噪声
 * 会让它每几毫秒在"到位/离开"之间翻转，串口刷屏、上位机也跟着抽。
 * 0.5度在减速比8时约0.011电机轴转，远大于编码器噪声。
 */
#define DEPART_TOLERANCE_DEG  1.5f

/* 进入容差带后要稳够这么久才算到位。
 *
 * 不能只看单次采样：电机减速停在目标上时会先冲过去再被拉回来，
 * 途中经过容差带、速度也过零，那一下的采样和"稳稳停住"长得一模一样。
 */
#define ARRIVE_SETTLE_MS      100U

/* 目标下发后多久没到位就报"没到位"。
 *
 * 满行程±45°、按速度上限3转/秒（输出轴约135度/秒）约0.67秒，
 * 加上加减速约1.2秒；给到3秒是当**故障检测**用的，宁松勿紧——
 * 它要抓的是"被挡住了、根本没在动"，不是"慢了半拍"。
 */
#define ARRIVE_TIMEOUT_MS     3000U

/* 单条总线每轮最多取走的帧数：及时排空积压，
 * 同时避免单条总线长时间占满主循环。 */
#define RX_FRAMES_PER_BUS     16U

/* 两条CAN总线：数组下标0对应FDCAN1，下标1对应FDCAN2 */
#define CAN_BUS_COUNT MOTOR_MANAGER_BUS_COUNT

/* 串口指令只给出节点号、不指定总线时使用。
 * 节点号在两条总线上保持全局唯一（配置校验会强制这一点），
 * 所以仍能唯一定位到一台电机。
 */
#define ANY_BUS_INDEX 0xFFU

/* 整条启动流程的总超时，从"接受启动请求"那一刻起计时。
 *
 * 队列满重试、步骤切换都不刷新它——这正是它存在的理由：
 * 发送队列持续满时，单步重试每20ms都等得到下一次机会，
 * 光靠单步门控永远退不出来，只有总计时能兜底。
 * 闭环确认阶段另有阶段性超时，两者互相独立、同时生效。
 */
#define START_TOTAL_TIMEOUT_MS   3000U

/* 闭环确认阶段的阶段性超时，沿用原有取值 */
#define CLOSED_LOOP_TIMEOUT_MS   1500U

/* 整个停止任务的总超时，沿用原有取值 */
#define STOP_TOTAL_TIMEOUT_MS    2000U

/* GROUP分批发送的节拍与总超时。
 *
 * 为什么必须分批：发送FIFO只有3格（main.c里TxFifoQueueElmtsNbr=3），
 * 1Mbps下一帧占线约110微秒，而发下一个目标的间隔只有几微秒。
 * 一口气发完整组时，第4帧必定撞上队列满——整组只要超过3台就必然只发出去3台。
 *
 * 2毫秒一帧：八台最坏16毫秒发完，比任何一条超时都短好几个数量级，
 * 但比110微秒的排空时间长得多，所以正常情况下一拍一帧、不会空转重试。
 * 这个值是节拍上限不是延时：队列已经空了也不会提前发，因为提前发就会
 * 立刻把FIFO重新填满，等于把"分批"又变回"一口气"。
 */
#define GROUP_SEND_INTERVAL_MS   2U

/* 整组发送的总超时。队列持续满时按时放弃，不无限占着这一组。
 * 取值只需覆盖"8台 × 2毫秒 = 16毫秒"的正常情况并留足余量；
 * 真正的拥塞由它兜底，不用等很久才告诉主机。
 */
#define GROUP_SEND_TOTAL_MS      500U

/* 配置表容量与总线数量在两张头文件里各写了一次，这里强制它们一致：
 * 不一致会导致按配置下标索引句柄数组时越界，或按节点数遍历时漏掉电机。
 */
_Static_assert(MOTOR_CONFIG_BUS_COUNT == MOTOR_MANAGER_BUS_COUNT,
               "motor_config.h与motor_manager.h里的CAN总线数量必须一致");
_Static_assert(MOTOR_CONFIG_MAX_NODES == MOTOR_MANAGER_MAX_NODES,
               "配置表容量与对外公开的容量上限必须一致");

/* 这是STM32的软件任务步骤，不是电机心跳中的axis_state。
 * 每次主循环只执行当前到期的一步，然后立即返回。
 */
typedef enum
{
    POS_START_NONE = 0,       /* 没有启动任务 */
    POS_START_VELOCITY,       /* 发送轨迹速度限制 */
    POS_START_ACCELERATION,   /* 发送轨迹加减速度限制 */
    POS_START_MODE,           /* 发送位置模式设置 */
    POS_START_TARGET,         /* 发送当前位置作为初始目标 */
    POS_START_CLOSED_LOOP,    /* 请求进入闭环 */
    POS_START_WAIT_HEARTBEAT  /* 等待心跳确认闭环成功 */
} PositionStartStep;

/* 速度模式启动步骤。帧的顺序与原来的阻塞版Motor_Start一致，
 * 只是把HAL_Delay换成主循环按20ms逐步推进。
 * 与位置启动互斥：任一时刻只有一条流程处于非NONE状态。
 */
typedef enum
{
    SPEED_START_NONE = 0,        /* 没有速度启动任务 */
    SPEED_START_CLEAR_ERRORS,    /* 清除驱动器锁存的错误 */
    SPEED_START_IDLE,            /* 先回到IDLE */
    SPEED_START_MODE,            /* 切换到速度模式 */
    SPEED_START_ZERO,            /* 速度给0，不沿用驱动器里的旧值 */
    SPEED_START_CLOSED_LOOP,     /* 请求进入闭环 */
    SPEED_START_WAIT_HEARTBEAT,  /* 等新心跳确认闭环 */
    SPEED_START_SET_VELOCITY     /* 确认闭环后再给目标速度 */
} SpeedStartStep;

/* 软件停止任务步骤，不是驱动器axis_state */
typedef enum
{
    MOTOR_STOP_NONE = 0,
    MOTOR_STOP_SEND,       /* 尝试发送IDLE */
    MOTOR_STOP_DRAIN,      /* 等待发送队列排空 */
    MOTOR_STOP_CONFIRM,    /* 等待新的IDLE心跳 */
    MOTOR_STOP_FAILED      /* 未确认成功，禁止重新启动 */
} MotorStopStep;

typedef struct
{
    Motor_t motor;
    uint8_t position_requested;
    uint8_t bus_index; /* 本电机所在总线，收帧时用它校验来源 */

    /* 1表示Init已经把这个槽位绑定完成。FindMotor只认configured为1的槽位，
     * 所以清零的内存永远匹配不到节点——清零后node_id是0，
     * 若只比节点号，查询节点0会误命中第一个槽位。
     */
    uint8_t configured;

    /* 该电机的固定配置（减速比、方向、限位、速度上限）。
     * 只读，指向调用方传入的配置表；运行状态一律不进配置表。
     */
    const MotorConfig *cfg;

    /* 指向本电机使用的CAN控制器，所有发送都使用它 */
    FDCAN_HandleTypeDef *can;

    /* 每台电机独立记录启动进度，多台可交替推进 */
    PositionStartStep start_step;
    uint32_t start_step_tick;      /* 最近一次步骤切换的时间，单位ms */
    uint32_t start_begin_tick;     /* 整条位置启动流程的起点，用于总超时 */
    uint32_t start_heartbeat_tick; /* 闭环请求发送前的心跳时间，用于区分旧反馈 */
    float start_hold_rev;          /* 启动时捕获的保持位置，单位：电机轴转数 */

    /* 速度启动任务，与位置启动互斥 */
    SpeedStartStep speed_step;
    uint32_t speed_step_tick;      /* 最近一次步骤切换的时间，单位ms */
    uint32_t speed_begin_tick;     /* 整条速度启动流程的起点，用于总超时 */
    uint32_t speed_heartbeat_tick; /* 闭环请求前的心跳时间，用于区分旧反馈 */

    /* 速度目标有两个维度，都要分开存，各混一次就会各错一处。
     *
     * 维度一：关节方向还是驱动器方向。
     * speed_joint_rev_s  用户请求的原值，正负号是关节正方向，事件上报用它；
     * speed_driver_rev_s 乘过方向的电机轴值，这才是真正发给驱动器的。
     * 两者只差一个符号，但"操作者请求的方向"和"驱动器收到的方向"
     * 是两件不同的事，合成一个字段就必然有一边是错的。
     *
     * 维度二："已经发出去"还是"还等着发"。
     * speed_*_rev_s          最后一次确实入队成功的目标，GetStatus上报它；
     * speed_pending_*_rev_s  启动任务里等着发的那一个，只有SET_VELOCITY那一步读它。
     *
     * 为什么非分不可：接受启动请求时帧还没发，队列可能一直满到总超时。
     * 那时若把请求值直接写进speed_*，GetStatus就会报出一个从没上过总线的
     * 目标速度，与"最后一次成功下发"这句话正好相反。
     */
    float speed_joint_rev_s;
    float speed_driver_rev_s;
    float speed_pending_joint_rev_s;
    float speed_pending_driver_rev_s;

    MotorStopStep stop_step;
    uint32_t stop_begin_tick;     /* 整个停止任务开始时间 */
    uint32_t stop_attempt_tick;   /* 上次发送尝试时间 */
    uint32_t stop_heartbeat_tick; /* 用于识别新的心跳 */

    /* 到位跟踪。position_commanded为0时其余字段全部无意义，
     * 不需要用NAN之类的东西表示"没有目标"。
     */
    uint8_t  position_commanded;     /* 1=有未完成的目标正在跟踪 */
    uint8_t  position_arrived;       /* 1=已到位（在容差内且停稳） */
    uint8_t  position_timeout_reported; /* 这个目标是否已经报过超时 */
    uint32_t position_target_tick;   /* 目标下发时刻，用于到位超时 */
    uint32_t position_settle_tick;   /* 进入"容差内且停稳"的时刻，0=不在该状态 */
    float    position_target_deg;    /* 目标角度，度，关节方向 */

    /* 节点健康的上一次判定结果，只用于边沿检测。
     *
     * 三个都从0开始，也就意味着"上电时所有节点都算离线"：
     * 首次收到心跳必然构成一次0→1的翻转，正好报出第一条NODE_ONLINE。
     * 反过来，**一台从头到尾没说过话的节点不会产生任何事件**——
     * 没有翻转可报。这是刻意的：上电瞬间给八台电机各刷一条"掉线"
     * 是纯噪声。想确认"该来的都来了没有"要看状态查询，不是靠事件。
     *
     * health_axis_error 存的是上一次看到的错误码而不是"有没有错"，
     * 这样错误码从1变成5也算一次新信息，会再报一条。
     */
    uint8_t  health_online;
    uint8_t  health_feedback;
    uint32_t health_axis_error;
} MotorSlot;

/* 按容量上限定长，实际使用前node_count个槽位；未用到的槽位configured为0 */
static MotorSlot motors[MOTOR_CONFIG_MAX_NODES];

/* 本次绑定的电机台数，1..MOTOR_CONFIG_MAX_NODES。未就绪时为0 */
static uint8_t node_count;

/* 最近一次初始化的失败原因，供应用层打印诊断 */
static MotorConfig_Error init_error;
static uint8_t init_error_index;

/* 保存两条总线，用于初始化和轮流接收 */
static FDCAN_HandleTypeDef *can_buses[CAN_BUS_COUNT];

/* 初始化就绪标记。0表示节点表尚未绑定（Init没调用或调用失败），
 * 此时控制接口一律拒绝、Process不运行，因为总线句柄还不可用。
 */
static uint8_t manager_ready;

/* 诊断计数：用来区分“总线上根本没有帧”和“有帧但节点号对不上”。
 * 这两种情况在状态输出里都表现为OFFLINE，只有这里能分开。
 */
static uint32_t bus_rx_count[CAN_BUS_COUNT];
static uint32_t bus_rx_dropped[CAN_BUS_COUNT];
static uint32_t bus_last_unknown_id[CAN_BUS_COUNT];

/* 收到心跳的标记，由应用层取走用于板载活动指示。
 * 用标记而不是计数器：一个主循环周期内收到多个心跳只提示一次，
 * 指示灯含义不变，也避免回调被高频事件刷屏。
 */
static uint8_t heartbeat_activity;

static MotorManager_EventCallback event_callback;
static void *event_user;

/* 主机链路看门狗。timeout为0表示不启用（默认），此时下面两个值都不参与判断。
 * host_alive_tick只在NotifyHostAlive里更新，SetHostTimeout也会重置它——
 * 否则"刚启用"会被当成"已经失联很久"，一启用就立刻停一次车。
 */
static uint32_t host_timeout_ms;
static uint32_t host_alive_tick;

/* GROUP的待发队列。同一时刻最多一组：两组交错发送会让"哪台属于哪一组"
 * 失去意义，先来的那组还在发时后到的直接返回GROUP_BUSY。
 *
 * node_id/angle_deg在受理时存下来，而不是发送时再去查：
 * 发送要跨好几个主循环周期，这期间配置表不会变，但把"这一组是谁"固定住
 * 才能保证进度上报和事件里的下标始终对得上同一个东西。
 *
 * target_rev不存：目标转数是按当时的零点算的，而零点可能在这几毫秒里
 * 被掉线清掉。每帧发送前重新算一次，算出来不一样就说明现场变了。
 */
static struct
{
    uint8_t active;      /* 1=有一组正在发送 */
    uint8_t count;       /* 本组目标总数 */
    uint8_t next;        /* 下一个要发的下标 */
    uint8_t sent;        /* 已成功入队的帧数 */
    uint32_t begin_tick; /* 整组总超时起点，受理那一刻，之后不刷新 */
    uint32_t attempt_tick; /* 上一次尝试发送的时刻，用于节拍门控 */
    uint8_t node_id[MOTOR_CONFIG_MAX_NODES];
    float   angle_deg[MOTOR_CONFIG_MAX_NODES];
} group_send;

/* 清空节点表并全部标记为未绑定。Init开头和每条失败路径都走这里，
 * 保证"未就绪"和"节点表为空"始终同时成立。
 * node_id一并写成INVALID_NODE而不是留0：configured已经能挡住误匹配，
 * 这里再写sentinel，任何按节点号遍历的代码也不会把空槽位当成节点0。
 */
static void ClearNodeTable(void)
{
    memset(motors, 0, sizeof(motors));
    for (size_t i = 0U; i < MOTOR_CONFIG_MAX_NODES; i++)
    {
        motors[i].motor.node_id = MOTOR_MANAGER_INVALID_NODE;
        motors[i].configured = 0U;
    }
}

/* 查找失败返回NULL，绝不能把未知ID默认为第一台电机。
 * 未绑定的槽位一律跳过：节点表清零后node_id是0，
 * 只比节点号的话查询节点0会误命中第一个槽位。
 * bus_index传入ANY_BUS_INDEX时只比节点号（应用层按节点发来的请求）；
 * 传入具体总线时要求两者同时匹配，避免另一条总线上的同号节点覆盖本机记录。
 */
static MotorSlot *FindMotor(uint8_t node_id, uint8_t bus_index)
{
    for (size_t i = 0U; i < node_count; i++)
    {
        if (motors[i].configured == 0U) continue;
        if (motors[i].motor.node_id != node_id) continue;
        if (bus_index != ANY_BUS_INDEX &&
            motors[i].bus_index != bus_index) continue;
        return &motors[i];
    }
    return NULL;
}

static uint8_t MotorOnline(const Motor_t *motor, uint32_t now)
{
    return motor->heartbeat_valid != 0U &&
           (uint32_t)(now - motor->heartbeat_tick) <= HEARTBEAT_TIMEOUT_MS;
}

/* "这台电机上线到现在一次都没出现过"，用来把配置表里的预留条目
 * 和真的接了线又断了的电机区分开。
 *
 * 不能拿MotorOnline的反面来代替：开机后1秒内心跳超时还没到
 * （now-0不大于HEARTBEAT_TIMEOUT_MS），那时连一台都没收到的节点
 * 反而会被判成在线。
 */
static uint8_t MotorNeverSeen(const Motor_t *motor)
{
    return (motor->heartbeat_valid == 0U) ? 1U : 0U;
}

static uint8_t FeedbackFresh(const Motor_t *motor, uint32_t now)
{
    return motor->feedback_valid != 0U &&
           (uint32_t)(now - motor->feedback_tick) <= FEEDBACK_TIMEOUT_MS;
}

/* 输出轴角度，单位：度，相对该电机的软件零点，正负号按配置方向。
 *
 * 这是全模块唯一一处角度换算，状态查询和越限保护都用它——
 * 两处各算一遍的话，改了减速比或方向只改一处，就会出现
 * "STATUS显示没越限、保护却判定越限"这种互相矛盾的输出。
 *
 * 返回NAN表示这个角度算不出来：没有反馈、位置不是有限数，或者减速比非法。
 * 调用方必须先判isfinite再用，不要当0处理。
 *
 * 未设零点时零点值是0，算出来的是相对上电位置的转角，STATUS照样显示它
 * （调试阶段没设零点也要能看数）。越限保护靠入口把关，不在这里判：
 * StartVelocity要求先设零点，而SetZero又要求run_requested为0，
 * 所以一台正在速度模式下跑的电机，零点必然有效。
 */
static float OutputAngleDeg(const MotorSlot *slot)
{
    const Motor_t *motor = &slot->motor;

    if (motor->feedback_valid == 0U) return NAN;
    if (!isfinite(motor->position_rev)) return NAN;
    if (!isfinite(motor->zero_position_rev)) return NAN;
    if (!isfinite(slot->cfg->gear_ratio) || slot->cfg->gear_ratio <= 0.0f) return NAN;

    return slot->cfg->direction *
           (motor->position_rev - motor->zero_position_rev) *
           (360.0f / slot->cfg->gear_ratio);
}

/* 速度模式是否已经越限、而且还在往限位外推。
 *
 * 只在速度模式下判：位置模式的目标在下发前已经过一次限位检查
 * （MotorManager_SetPosition的REJECTED_RANGE），驱动器自己走梯形轨迹，
 * 这里再按反馈角度判一次，会在目标正好等于限位、伺服略有超调时误触发。
 *
 * "还在往外推"这一条不能省：已经越限的电机如果正被命令往回开，
 * 正是纠偏的时候，此时把它停掉等于把电机锁在限位外面。
 * 这里比的是speed_joint_rev_s（关节方向），和angle_deg同一个坐标系，
 * 拿speed_driver_rev_s来比会在方向为-1时得出相反的结论。
 *
 * 反馈不新鲜时返回0：不知道电机在哪，不能拿旧角度停一台正在动的电机。
 * 反馈过期本身该由上层处理，不是越限保护的事。
 *
 * 不在这里判零点：能走到这一步的必然是一台正在速度模式下跑着的电机，
 * 而StartVelocity要求先设零点。把关只放在入口一处，这里再加一道
 * 就是永远不会被触发、也没法测的死代码。
 */
static uint8_t SpeedRunTripsLimit(const MotorSlot *slot, uint32_t now)
{
    /* 位置模式占用中不算速度模式 */
    if (slot->position_requested != 0U) return 0U;

    if (!FeedbackFresh(&slot->motor, now)) return 0U;

    float angle = OutputAngleDeg(slot);
    if (!isfinite(angle)) return 0U;

    float cmd = slot->speed_joint_rev_s;

    if (angle > slot->cfg->max_angle_deg && cmd > 0.0f) return 1U;
    if (angle < slot->cfg->min_angle_deg && cmd < 0.0f) return 1U;

    return 0U;
}

/* 送出异步事件。节点号统一由参数填写，避免调用点漏填。
 * 回调在主循环上下文执行，本函数只做一次结构体复制，不阻塞。
 */
static void EmitEvent(MotorManager_Event event, uint8_t node_id,
                      const MotorManager_EventInfo *extra)
{
    if (event_callback == NULL) return;

    MotorManager_EventInfo info = {0};
    if (extra != NULL) info = *extra;
    info.node_id = node_id;

    event_callback(event, &info, event_user);
}

/* 启动流程被取消后统一走这里退出闭环：先取消启动步骤，再登记停止。
 * 结果同样以STOP_SCHEDULED/STOP_ALREADY_PENDING事件送出，
 * 与应用层主动请求停止时看到的提示完全一致。
 */
static void AbortStartToIdle(MotorSlot *slot)
{
    MotorManager_Result result = MotorManager_RequestStop(slot->motor.node_id);

    if (result == MOTOR_MGR_ACCEPTED)
        EmitEvent(MOTOR_MGR_EVENT_STOP_SCHEDULED, slot->motor.node_id, NULL);
    else if (result == MOTOR_MGR_ACCEPTED_ALREADY)
        EmitEvent(MOTOR_MGR_EVENT_STOP_ALREADY_PENDING, slot->motor.node_id, NULL);
}

/* ------------------------------------------------------------------
 * 生命周期
 * ------------------------------------------------------------------ */

HAL_StatusTypeDef MotorManager_InitWithConfig(const MotorConfig *configs,
                                              uint8_t count,
                                              FDCAN_HandleTypeDef *can1,
                                              FDCAN_HandleTypeDef *can2)
{
    /* 先无条件回到未就绪：下面任何一条失败路径返回时，
     * 模块都停在这里，控制接口全拒绝，也不会误用半绑定的节点表。
     */
    manager_ready = 0U;
    node_count = 0U;
    init_error = MOTOR_CONFIG_OK;
    init_error_index = 0U;
    can_buses[0] = NULL;
    can_buses[1] = NULL;
    ClearNodeTable();
    heartbeat_activity = 0U;

    /* 正在发的那一组跟着一起作废：重新初始化会换掉整张节点表，
     * 旧的一组存的是旧表里的节点号和按旧零点算出来的目标，
     * 继续发出去就是发到一台已经不在这张表里的电机上。
     */
    memset(&group_send, 0, sizeof(group_send));

    /* 整表校验必须排在启动CAN和绑定电机之前，也排在任何"用bus_index索引
     * 句柄数组"的代码之前：非法下标活到这里就会把别的内存当CAN句柄用。
     * 校验不通过时两条总线都不启动，模块保持未就绪。
     */
    MotorConfig_Error err =
        MotorConfig_Validate(configs, count, &init_error_index);

    if (err != MOTOR_CONFIG_OK)
    {
        init_error = err;
        return HAL_ERROR;
    }

    /* 句柄为空不是配置表的问题，readiness仍然是0，
     * 但init_error保持OK，应用层据此区分"配置错了"和"总线句柄没传"。
     */
    if (can1 == NULL || can2 == NULL) return HAL_ERROR;

    if (BSP_CAN_Start(can1) != HAL_OK) return HAL_ERROR;

    if (BSP_CAN_Start(can2) != HAL_OK)
    {
        /* can1已经启动，这里不回滚外设：模块保持未就绪，没有任何接口会用到它。
         * 再次调用Init会重新尝试启动两条总线。
         */
        return HAL_ERROR;
    }

    can_buses[0] = can1;
    can_buses[1] = can2;

    /* 上电清空各节点记录，软件零点必须分别重新设置。
     * 只有走完这个循环、configured置1，节点才算已配置。
     * 只绑定配置表里真实存在的count台，其余槽位保持未配置。
     */
    for (uint8_t i = 0U; i < count; i++)
    {
        motors[i].cfg = &configs[i];
        motors[i].motor.node_id = configs[i].node_id;
        motors[i].bus_index = configs[i].bus_index;
        /* 每台电机绑定自己的总线，后续发送全部使用这个句柄。
         * bus_index已经过校验，落在0..CAN_BUS_COUNT-1内。
         */
        motors[i].can = can_buses[configs[i].bus_index];
        motors[i].configured = 1U;
    }

    node_count = count;

    memset(bus_rx_count, 0, sizeof(bus_rx_count));
    memset(bus_rx_dropped, 0, sizeof(bus_rx_dropped));
    memset(bus_last_unknown_id, 0, sizeof(bus_last_unknown_id));

    /* 配置全部合法、两条总线都启动、节点表全部绑定完成，才算就绪 */
    manager_ready = 1U;

    return HAL_OK;
}

HAL_StatusTypeDef MotorManager_Init(FDCAN_HandleTypeDef *can1,
                                    FDCAN_HandleTypeDef *can2)
{
    /* 默认配置表的封装，保持原有调用点不变 */
    return MotorManager_InitWithConfig(g_motor_config,
                                       MOTOR_CONFIG_DEFAULT_COUNT,
                                       can1, can2);
}

uint8_t MotorManager_GetInitError(MotorConfig_Error *out_error,
                                  uint8_t *out_index)
{
    if (out_error != NULL) *out_error = init_error;
    if (out_index != NULL) *out_index = init_error_index;

    /* 就绪了就没有失败原因可报；未就绪且init_error不是OK才是一次配置失败 */
    if (manager_ready != 0U || init_error == MOTOR_CONFIG_OK) return 0U;
    return 1U;
}

uint8_t MotorManager_IsReady(void)
{
    return manager_ready;
}

void MotorManager_SetEventCallback(MotorManager_EventCallback callback, void *user)
{
    event_callback = callback;
    event_user = user;
}

/* CAN ID高位携带节点地址，收到谁的帧就只更新谁的记录。
 * 节点号必须和总线同时匹配，否则另一条总线上的同号节点会污染本机记录。
 * 两条总线都要收：每条每次最多取16帧，及时排空积压，
 * 同时避免单条总线长时间占满主循环。
 * 两条总线的心跳都会置位活动标记，因此指示灯只表示“CAN上有活动”。
 */
static void ReceiveMotorFrames(void)
{
    for (uint8_t bus = 0U; bus < CAN_BUS_COUNT; bus++)
    {
        if (can_buses[bus] == NULL) continue;

        for (uint8_t i = 0U; i < RX_FRAMES_PER_BUS; i++)
        {
            BSP_CAN_Frame frame;
            HAL_StatusTypeDef status =
                BSP_CAN_Receive(can_buses[bus], &frame);
            if (status == HAL_BUSY) break;
            if (status != HAL_OK) continue;
            bus_rx_count[bus]++;

            MotorSlot *slot = FindMotor((uint8_t)(frame.id >> 5U), bus);
            if (slot == NULL)
            {
                /* 帧确实进来了，只是节点号没有配置：记录下来供总线诊断显示，
                 * 否则这里静默丢弃，串口上完全看不出区别。
                 */
                bus_rx_dropped[bus]++;
                bus_last_unknown_id[bus] = frame.id >> 5U;
                continue;
            }
            STW_RxResult result =
                Motor_ParseFrame(&slot->motor, &frame, HAL_GetTick());
            if (result == STW_RX_HEARTBEAT) heartbeat_activity = 1U;
        }
    }
}

/* 停止任务不使用HAL_Delay，由MotorManager_Process反复调用 */
static void ProcessMotorStop(MotorSlot *slot)
{
    if (slot->stop_step == MOTOR_STOP_NONE ||
        slot->stop_step == MOTOR_STOP_FAILED)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 整个任务最多等待2秒，超时不冒充成功 */
    if ((uint32_t)(now - slot->stop_begin_tick) >= STOP_TOTAL_TIMEOUT_MS)
    {
        slot->stop_step = MOTOR_STOP_FAILED;
        EmitEvent(MOTOR_MGR_EVENT_STOP_UNCONFIRMED, slot->motor.node_id, NULL);
        return;
    }

    switch (slot->stop_step)
    {
        case MOTOR_STOP_SEND:
            /* 从没收到过心跳的节点一帧都不发。
             *
             * 配置表里有条目不等于硬件接了。发给不存在节点的帧永远拿不到
             * ACK，而两条总线都是AutoRetransmission=ENABLE——FDCAN在这种
             * 模式下会把一帧重传到成功或bus-off为止，每次无ACK失败TEC加8、
             * 到256进bus-off，也就是大约32次重传（几毫秒）就能把那条总线
             * 打死，且总线上没有别的节点替它发128个隐性位就一直是off-bus。
             * RequestStopAll遍历所有已配置节点，所以没有这道保护的话，
             * 第一次按STOP ALL就会踩到。
             *
             * 只挡"从没出现过"的。真的接过、后来失联的电机照发不误，
             * 那是本流程原本的意图（失联时也要能试着让它停下来）。
             */
            if (MotorNeverSeen(&slot->motor) != 0U)
            {
                return;
            }

            /* 入队失败时每20ms重试，期间仍然处理串口和反馈 */
            if ((uint32_t)(now - slot->stop_attempt_tick) < 20U)
            {
                return;
            }

            slot->stop_attempt_tick = now;

            if (Motor_SetAxisState(
                    slot->can, slot->motor.node_id,
                    STW_STATE_IDLE) == HAL_OK)
            {
                slot->stop_step = MOTOR_STOP_DRAIN;
                EmitEvent(MOTOR_MGR_EVENT_IDLE_ENQUEUED, slot->motor.node_id, NULL);
            }
            break;

        case MOTOR_STOP_DRAIN:
            /* 取消软件启动任务不能撤回已经入队的闭环请求。
             * 当前使用FIFO模式，IDLE排在此前命令之后。
             * 先等队列排空，再观察后续的新心跳。
             *
             * 排空判断走BSP而不是直接读寄存器：本模块只跟BSP打交道，
             * 换成模拟总线时这段流程才有确定的回答。
             */
            if (BSP_CAN_TxQueueDrained(slot->can) != 0U)
            {
                slot->stop_heartbeat_tick =
                    slot->motor.heartbeat_tick;
                slot->stop_step = MOTOR_STOP_CONFIRM;
            }
            break;

        case MOTOR_STOP_CONFIRM:
            /* 队列排空仍不等于对方执行成功，必须等新反馈 */
            if (MotorOnline(&slot->motor, now) &&
                slot->motor.heartbeat_tick !=
                    slot->stop_heartbeat_tick &&
                slot->motor.axis_state == STW_STATE_IDLE)
            {
                slot->motor.run_requested = 0U;
                slot->position_requested = 0U;
                slot->stop_step = MOTOR_STOP_NONE;

                EmitEvent(MOTOR_MGR_EVENT_IDLE_CONFIRMED, slot->motor.node_id, NULL);
            }
            break;

        default:
            slot->stop_step = MOTOR_STOP_FAILED;
            EmitEvent(MOTOR_MGR_EVENT_STOP_INVALID_STEP, slot->motor.node_id, NULL);
            break;
    }
}

/* 每次调用最多推进一个步骤，不使用HAL_Delay。 */
static void ProcessPositionStart(MotorSlot *slot)
{
    if (slot->start_step == POS_START_NONE)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 启动期间失联或出现轴错误，取消任务并尝试退出闭环 */
    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_error != 0U)
    {
        MotorManager_EventInfo info = {0};
        info.abort_reason = MOTOR_MGR_ABORT_HEARTBEAT_OR_ERROR;
        EmitEvent(MOTOR_MGR_EVENT_POSITION_START_ABORTED,
                  slot->motor.node_id, &info);
        AbortStartToIdle(slot);
        return;
    }

    /* 总超时：从接受启动请求起算，队列满重试和步骤切换都不刷新它。
     * 放在闭环确认之前判断——闭环阶段自己还有1500ms的阶段性超时，
     * 但那个超时会被前面耗掉的时间推到总超时之后，此时应当以总超时为准。
     * 用无符号差值比较，系统计时回绕后仍然成立。
     */
    if ((uint32_t)(now - slot->start_begin_tick) >= START_TOTAL_TIMEOUT_MS)
    {
        MotorManager_EventInfo info = {0};
        info.abort_reason = MOTOR_MGR_ABORT_TOTAL_TIMEOUT;
        EmitEvent(MOTOR_MGR_EVENT_POSITION_START_TIMEOUT,
                  slot->motor.node_id, &info);
        AbortStartToIdle(slot);
        return;
    }

    /* 闭环请求发出后，等待新心跳确认，而非只看发送返回值 */
    if (slot->start_step == POS_START_WAIT_HEARTBEAT)
    {
        if (slot->motor.heartbeat_tick != slot->start_heartbeat_tick &&
            slot->motor.axis_state == STW_STATE_CLOSED_LOOP)
        {
            slot->start_step = POS_START_NONE;
            EmitEvent(MOTOR_MGR_EVENT_POSITION_READY, slot->motor.node_id, NULL);
        }
        else if ((uint32_t)(now - slot->start_step_tick) >=
                 CLOSED_LOOP_TIMEOUT_MS)
        {
            MotorManager_EventInfo info = {0};
            info.abort_reason = MOTOR_MGR_ABORT_CLOSED_LOOP_TIMEOUT;
            EmitEvent(MOTOR_MGR_EVENT_POSITION_START_TIMEOUT,
                      slot->motor.node_id, &info);
            AbortStartToIdle(slot);
        }

        return;
    }

    /* 进入闭环之前，驱动器应当保持IDLE */
    if (slot->motor.axis_state != STW_STATE_IDLE)
    {
        MotorManager_EventInfo info = {0};
        info.abort_reason = MOTOR_MGR_ABORT_NOT_IDLE;
        EmitEvent(MOTOR_MGR_EVENT_POSITION_START_ABORTED,
                  slot->motor.node_id, &info);
        AbortStartToIdle(slot);
        return;
    }

    /* 时间未到就返回，主循环仍能接收串口和CAN反馈 */
    if ((uint32_t)(now - slot->start_step_tick) < 20U)
    {
        return;
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    PositionStartStep next_step = POS_START_NONE;

    switch (slot->start_step)
    {
        case POS_START_VELOCITY:
            status = Motor_SetTrajectoryVelocity(
                slot->can, slot->motor.node_id, 0.5f);
            next_step = POS_START_ACCELERATION;
            break;

        case POS_START_ACCELERATION:
            status = Motor_SetTrajectoryAcceleration(
                slot->can, slot->motor.node_id, 1.0f, 1.0f);
            next_step = POS_START_MODE;
            break;

        case POS_START_MODE:
            status = Motor_SetPositionMode(
                slot->can, slot->motor.node_id);
            next_step = POS_START_TARGET;
            break;

        case POS_START_TARGET:
            /* 写初始目标时重新捕获近期位置，避免使用过旧位置 */
            if (!FeedbackFresh(&slot->motor, now) ||
                !isfinite(slot->motor.position_rev) ||
                !isfinite(slot->motor.velocity_rev_s) ||
                fabsf(slot->motor.velocity_rev_s) > MOTOR_STOPPED_REV_S)
            {
                MotorManager_EventInfo info = {0};
                info.abort_reason = MOTOR_MGR_ABORT_POSITION_NOT_STABLE;
                EmitEvent(MOTOR_MGR_EVENT_POSITION_START_ABORTED,
                          slot->motor.node_id, &info);
                AbortStartToIdle(slot);
                return;
            }

            slot->start_hold_rev = slot->motor.position_rev;
            status = Motor_SetPosition(
                slot->can, slot->motor.node_id,
                slot->start_hold_rev);
            next_step = POS_START_CLOSED_LOOP;
            break;

        case POS_START_CLOSED_LOOP:
            /* 保存此前的心跳时间，后面必须等新的心跳 */
            slot->start_heartbeat_tick = slot->motor.heartbeat_tick;
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id,
                STW_STATE_CLOSED_LOOP);
            next_step = POS_START_WAIT_HEARTBEAT;
            break;

        default:
            {
                MotorManager_EventInfo info = {0};
                info.abort_reason = MOTOR_MGR_ABORT_INVALID_STEP;
                EmitEvent(MOTOR_MGR_EVENT_POSITION_START_ABORTED,
                          slot->motor.node_id, &info);
                AbortStartToIdle(slot);
            }
            return;
    }

    /* 队列满不是失败：本帧没进队列，保持当前步骤，20ms后重发同一帧。
     * 这里刷新start_step_tick只影响20ms单步门控，重试次数本身不设上限；
     * 兜底的是函数开头那个从接受请求起算的总超时，它不随重试刷新。
     */
    if (status == HAL_BUSY)
    {
        slot->start_step_tick = HAL_GetTick();
        return;
    }

    if (status != HAL_OK)
    {
        EmitEvent(MOTOR_MGR_EVENT_POSITION_START_TX_FAIL,
                  slot->motor.node_id, NULL);
        AbortStartToIdle(slot);
        return;
    }

    /* 本步成功入队，记录下一步及开始等待的时间 */
    slot->start_step = next_step;
    slot->start_step_tick = HAL_GetTick();
}

/* 每次调用最多推进一步，不使用HAL_Delay。
 * 等待闭环确认期间主循环照常处理串口和CAN反馈。
 */
static void ProcessSpeedStart(MotorSlot *slot)
{
    if (slot->speed_step == SPEED_START_NONE)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 启动期间失联或出现轴错误，取消任务并尝试退出闭环 */
    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_error != 0U)
    {
        MotorManager_EventInfo info = {0};
        info.abort_reason = MOTOR_MGR_ABORT_HEARTBEAT_OR_ERROR;
        EmitEvent(MOTOR_MGR_EVENT_SPEED_START_ABORTED,
                  slot->motor.node_id, &info);
        AbortStartToIdle(slot);
        return;
    }

    /* 总超时：与位置启动同一套规则，从接受速度启动请求起算。
     * 放在闭环确认之前，理由同ProcessPositionStart。
     */
    if ((uint32_t)(now - slot->speed_begin_tick) >= START_TOTAL_TIMEOUT_MS)
    {
        MotorManager_EventInfo info = {0};
        info.abort_reason = MOTOR_MGR_ABORT_TOTAL_TIMEOUT;
        EmitEvent(MOTOR_MGR_EVENT_SPEED_START_TIMEOUT,
                  slot->motor.node_id, &info);
        AbortStartToIdle(slot);
        return;
    }

    /* 闭环请求发出后等待新心跳确认，而非只看发送返回值 */
    if (slot->speed_step == SPEED_START_WAIT_HEARTBEAT)
    {
        if (slot->motor.heartbeat_tick != slot->speed_heartbeat_tick &&
            slot->motor.axis_state == STW_STATE_CLOSED_LOOP)
        {
            slot->speed_step = SPEED_START_SET_VELOCITY;
            slot->speed_step_tick = now;
        }
        else if ((uint32_t)(now - slot->speed_step_tick) >=
                 CLOSED_LOOP_TIMEOUT_MS)
        {
            MotorManager_EventInfo info = {0};
            info.abort_reason = MOTOR_MGR_ABORT_CLOSED_LOOP_TIMEOUT;
            EmitEvent(MOTOR_MGR_EVENT_SPEED_START_TIMEOUT,
                      slot->motor.node_id, &info);
            AbortStartToIdle(slot);
        }

        return;
    }

    /* 时间未到就返回，主循环仍能接收串口和CAN反馈 */
    if ((uint32_t)(now - slot->speed_step_tick) < 20U)
    {
        return;
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    SpeedStartStep next_step = SPEED_START_NONE;

    switch (slot->speed_step)
    {
        case SPEED_START_CLEAR_ERRORS:
            status = Motor_ClearErrors(slot->can, slot->motor.node_id);
            next_step = SPEED_START_IDLE;
            break;

        case SPEED_START_IDLE:
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id, STW_STATE_IDLE);
            next_step = SPEED_START_MODE;
            break;

        case SPEED_START_MODE:
            status = Motor_SetVelocityMode(slot->can, slot->motor.node_id);
            next_step = SPEED_START_ZERO;
            break;

        case SPEED_START_ZERO:
            /* 先给零速度，避免重新闭环时沿用驱动器里的旧速度。
             * 这一帧是启动流程自己的保护动作，不是操作者要的目标，
             * 所以无论成没成功都不写进speed_*记录：写进去会让GetStatus
             * 在目标还没发出去的时候报成0，把上一条历史值也一并抹掉。
             */
            status = Motor_SetVelocity(
                slot->can, slot->motor.node_id, 0.0f);
            next_step = SPEED_START_CLOSED_LOOP;
            break;

        case SPEED_START_CLOSED_LOOP:
            /* 保存此前的心跳时间，后面必须等新的心跳 */
            slot->speed_heartbeat_tick = slot->motor.heartbeat_tick;
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id, STW_STATE_CLOSED_LOOP);
            next_step = SPEED_START_WAIT_HEARTBEAT;
            break;

        case SPEED_START_SET_VELOCITY:
            /* 发的是"待发送"那个，不是"已下发"那个：
             * 后者是上一次成功的值，从这里发出去会让电机按旧速度转。
             */
            status = Motor_SetVelocity(
                slot->can, slot->motor.node_id,
                slot->speed_pending_driver_rev_s);
            next_step = SPEED_START_NONE;
            break;

        default:
            {
                MotorManager_EventInfo info = {0};
                info.abort_reason = MOTOR_MGR_ABORT_INVALID_STEP;
                EmitEvent(MOTOR_MGR_EVENT_SPEED_START_ABORTED,
                          slot->motor.node_id, &info);
                AbortStartToIdle(slot);
            }
            return;
    }

    /* 与位置启动一致：队列满时保持当前步骤重发，不中止整条启动流程。
     * 兜底同样是函数开头的总超时，见ProcessPositionStart里的说明。
     */
    if (status == HAL_BUSY)
    {
        slot->speed_step_tick = HAL_GetTick();
        return;
    }

    if (status != HAL_OK)
    {
        EmitEvent(MOTOR_MGR_EVENT_SPEED_START_TX_FAIL,
                  slot->motor.node_id, NULL);
        AbortStartToIdle(slot);
        return;
    }

    /* 本步成功入队，记录下一步及开始等待的时间 */
    slot->speed_step = next_step;
    slot->speed_step_tick = HAL_GetTick();

    if (next_step == SPEED_START_NONE)
    {
        /* 只有SET_VELOCITY这一步会把next_step置成NONE，走到这里就说明
         * 目标速度那一帧确实入队成功了——此时才把待发送值落到"已下发"记录。
         * 记录放在这里而不是"接受请求"那一刻，是因为中间隔着整条启动流程；
         * 队列若从这里开始一直满到总超时，记录就该停在旧值上不动。
         */
        slot->speed_joint_rev_s = slot->speed_pending_joint_rev_s;
        slot->speed_driver_rev_s = slot->speed_pending_driver_rev_s;

        /* 两个值一起报出去：velocity_rev_s是操作者请求的关节方向，
         * 应用层据它提示正转/反转；驱动器实际收到的是另一个符号，
         * 查总线或读驱动器回显时才对得上，所以也一并带上。
         */
        MotorManager_EventInfo info = {0};
        info.velocity_rev_s = slot->speed_joint_rev_s;
        info.velocity_driver_rev_s = slot->speed_driver_rev_s;
        EmitEvent(MOTOR_MGR_EVENT_SPEED_READY, slot->motor.node_id, &info);
    }
}

/* 运行期监控：启动流程走完之后，软件以为电机在跑（run_requested=1），
 * 但驱动器可能因为总线中断、自身报错或看门狗而退出了闭环。
 * 这种脱节不出声，后果是S/R只更新速度却不重新启动、P和Z被运行标记挡住。
 *
 * 这里发现后就地降级：清掉运行标记，让下一次启动重新走完整入口检查。
 * 刻意不发任何CAN：驱动器可能还在运动，停不停由操作者决定；
 * 失联时发也送不到，等总线恢复后那条迟到的IDLE会突然生效。
 *
 * 心跳超时沿用全局的1秒，前提是驱动器心跳周期远小于它。
 * 若将来心跳周期接近1秒，这里必须改成“连续多次超时”再确认，否则会误判。
 */
/* 两道运行期保护（越限、主机失联）触发后统一走这里：先上报原因，再登记停止。
 *
 * 停止流程本身还在跑时不重复上报。它已经在那条路上了，再报一次只会刷屏；
 * 而停止失败(FAILED)之后再触发就再报一次——"电机停不下来"这条信息
 * 远比"又触发了一次保护"重要，值得反复说。所以判据是stop_step，
 * 不是另设一个"已上报"标记：停止流程自己就是最准的去抖器。
 */
static void TripProtectionStop(MotorSlot *slot, MotorManager_Event event)
{
    if (slot->stop_step != MOTOR_STOP_NONE &&
        slot->stop_step != MOTOR_STOP_FAILED)
    {
        return;
    }

    /* 带上触发时的角度和当时的目标速度，事后才能判断"停在哪、本来要去哪"。
     * 角度仍可能是NAN（没收到过位置反馈），原样传出去由应用层显示成n/a，
     * 不要在这里换成0——那会把"不知道"说成"在零点"。
     */
    MotorManager_EventInfo info = {0};
    info.angle_deg = OutputAngleDeg(slot);
    info.velocity_rev_s = slot->speed_joint_rev_s;
    info.velocity_driver_rev_s = slot->speed_driver_rev_s;

    EmitEvent(event, slot->motor.node_id, &info);

    AbortStartToIdle(slot);
}

/* ------------------------------------------------------------------
 * 到位跟踪
 *
 * 只跟踪应用层显式下发的目标。按P进入位置保持时驱动器也会收到一帧目标，
 * 但那是"就待在这儿"，跟进去的结果是每次P都立刻报一次到位，纯噪声。
 * ------------------------------------------------------------------ */

/* 放弃当前跟踪的目标。停止流程登记、位置模式结束、目标被新目标顶替时都用它。
 * 三个字段必须一起清：留下position_arrived会让状态查询继续报"已到位"，
 * 而那个"到位"属于一个已经不存在的目标。
 */
static void ClearArrivalTracking(MotorSlot *slot)
{
    slot->position_commanded = 0U;
    slot->position_arrived = 0U;
    slot->position_timeout_reported = 0U;
    slot->position_settle_tick = 0U;
}

/* 登记一个新目标并重新计时。只在目标帧确实入队之后调用。 */
static void StartArrivalTracking(MotorSlot *slot, float angle_deg, uint32_t now)
{
    slot->position_target_deg = angle_deg;
    slot->position_target_tick = now;
    slot->position_commanded = 1U;

    /* 上面三个是新目标的；下面三个是"当前进度"，必须归零。
     * 不清position_arrived的话，新目标还没动，状态查询就已经在报
     * 上一个目标的"已到位"了。
     */
    slot->position_arrived = 0U;
    slot->position_timeout_reported = 0U;
    slot->position_settle_tick = 0U;
}

/* 到位跟踪主循环。每次调用最多推进一次判定，不发任何CAN帧。
 *
 * 这里刻意不设"是否已上报"之外的任何去抖标志：稳态是每轮都要看一次的，
 * 没有东西能像stop_step那样天然当去抖器，所以position_timeout_reported
 * 这个标记是必需的——条件一旦成立就一直成立，没有它每轮都会刷一条。
 */
static void MonitorArrival(MotorSlot *slot)
{
    if (slot->position_commanded == 0U) return;

    /* 位置模式已经结束（停止确认、或MonitorRunning判定与驱动器脱节）。
     * 那之后电机是"被命令停下"的，再报一条"没到位"没有意义。
     * 这条判断必须在下面所有分支之前：脱节那一轮的角度可能正好在容差外，
     * 放过去就会多报一条DEPARTED。
     */
    if (slot->position_requested == 0U)
    {
        ClearArrivalTracking(slot);
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 反馈不可信就不判定，并且把"稳了多久"清零：
     * 拿一个陈旧的角度去比，会得出"到了"的错误结论——那比不报更糟，
     * 上位机会据此放心地做下一步动作。
     */
    if (!FeedbackFresh(&slot->motor, now) ||
        !isfinite(slot->motor.velocity_rev_s))
    {
        slot->position_settle_tick = 0U;
        return;
    }

    float angle = OutputAngleDeg(slot);
    if (!isfinite(angle))
    {
        slot->position_settle_tick = 0U;
        return;
    }

    float error = fabsf(angle - slot->position_target_deg);

    /* "在容差内"和"停稳"必须同时成立。只看角度的话，电机高速穿过目标
     * 的那一瞬间也会满足条件。
     */
    uint8_t settled = (error <= ARRIVE_TOLERANCE_DEG &&
                       fabsf(slot->motor.velocity_rev_s) <= MOTOR_STOPPED_REV_S)
                    ? 1U : 0U;

    if (settled == 0U)
    {
        slot->position_settle_tick = 0U;
    }
    else if (slot->position_settle_tick == 0U)
    {
        /* 刚进入这个状态，开始计时 */
        slot->position_settle_tick = now;
    }

    if (slot->position_arrived != 0U)
    {
        /* 已经到位，只看还在不在。用更宽的DEPART_TOLERANCE_DEG判定离开，
         * 否则会停在容差边缘反复翻转。
         */
        if (error > DEPART_TOLERANCE_DEG)
        {
            slot->position_arrived = 0U;
            slot->position_settle_tick = 0U;

            MotorManager_EventInfo info = {0};
            info.angle_deg = angle;
            info.target_angle_deg = slot->position_target_deg;
            EmitEvent(MOTOR_MGR_EVENT_POSITION_DEPARTED,
                      slot->motor.node_id, &info);
        }
        return;
    }

    if (slot->position_settle_tick != 0U &&
        (uint32_t)(now - slot->position_settle_tick) >= ARRIVE_SETTLE_MS)
    {
        slot->position_arrived = 1U;

        MotorManager_EventInfo info = {0};
        info.angle_deg = angle;
        info.target_angle_deg = slot->position_target_deg;
        EmitEvent(MOTOR_MGR_EVENT_POSITION_REACHED, slot->motor.node_id, &info);
        return;
    }

    /* 超时分支排在到位判定之后：正好在这一轮到位的不该被报成"没到位"。
     * 报过之后只置标记，**不中止跟踪**——超时说的是"还没到"，不是
     * "不会到了"，之后真到了仍然要报POSITION_REACHED。
     */
    if (slot->position_timeout_reported == 0U &&
        (uint32_t)(now - slot->position_target_tick) >= ARRIVE_TIMEOUT_MS)
    {
        slot->position_timeout_reported = 1U;

        MotorManager_EventInfo info = {0};
        info.angle_deg = angle;
        info.target_angle_deg = slot->position_target_deg;
        EmitEvent(MOTOR_MGR_EVENT_POSITION_NOT_REACHED,
                  slot->motor.node_id, &info);
    }
}

static void MonitorRunning(MotorSlot *slot)
{
    /* 只在稳态运行期检查：启动和停止流程各自有失联与错误处理，
     * 这里插手会重复报告，还会和它们的取消逻辑抢状态。
     * STOP_FAILED算“没有停止任务在跑”：那条流程已经放弃，
     * 若不在这里接手，一次失败的停止会让该电机永远不再被监控。
     *
     * 注意这里会清掉run_requested，停止流程超时失败时也是：
     * RequestStop把它置1只是"确认退出闭环前先占住运行流程"的临时手段，
     * 那条流程一旦放弃，占着就没意义了；此时若驱动器自己报的是非闭环状态，
     * 就说明"软件以为在跑、实际没在跑"的脱节已经解除，这里如实清掉。
     *
     * 放行不等于可以重新启动：真正拦人的是stop_step，它停在FAILED上，
     * 四个入口（起速度/起位置/下发位置/置零）都以它为准，与run_requested无关。
     * 所以"成功停止"和"放弃停止"两条路都不会让电机被悄悄重新开起来。
     */
    if (slot->motor.run_requested == 0U ||
        slot->start_step != POS_START_NONE ||
        slot->speed_step != SPEED_START_NONE ||
        (slot->stop_step != MOTOR_STOP_NONE &&
         slot->stop_step != MOTOR_STOP_FAILED))
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    uint8_t release_reason;

    if (slot->motor.axis_error != 0U)
    {
        release_reason = MOTOR_MGR_RELEASE_AXIS_ERROR;
    }
    else if (!MotorOnline(&slot->motor, now))
    {
        /* 失联时驱动器状态未知：可能已经停了，也可能还在按最后的速度转 */
        release_reason = MOTOR_MGR_RELEASE_HEARTBEAT_LOST;
    }
    else if (slot->motor.axis_state != STW_STATE_CLOSED_LOOP)
    {
        release_reason = MOTOR_MGR_RELEASE_LEFT_CLOSED_LOOP;
    }
    else if (SpeedRunTripsLimit(slot, now))
    {
        /* 越限保护：电机和链路都是好的，是命令本身要把关节开出限位。
         * 这里不能走下面的"释放运行标记"——那只清软件标记、一帧都不发，
         * 电机照样按原速度往外转。必须登记停止流程真的把它停下来。
         */
        TripProtectionStop(slot, MOTOR_MGR_EVENT_SPEED_LIMIT_TRIPPED);
        return;
    }
    else
    {
        return;
    }

    /* 软件不再认为它在运行。驱动器实际状态必须查状态，
     * 不能因为这里报了降级就假设电机已经停下。
     */
    slot->motor.run_requested = 0U;
    slot->position_requested = 0U;

    /* 三种原因都可能是“电机还在动”：失联时状态未知，退出闭环后是在惯性滑行。
     * 所以上报的是要确认它真的停了，而不是让人以为已经安全。
     * 带上最后已知的状态：失联时它是判断“多半还在转”的唯一线索
     * （STATE=8表示最后收到它时还在闭环）。
     */
    MotorManager_EventInfo info = {0};
    info.release_reason = release_reason;
    info.last_axis_state = slot->motor.axis_state;
    EmitEvent(MOTOR_MGR_EVENT_RUN_RELEASED, slot->motor.node_id, &info);
}

/* 节点健康：上线/掉线、驱动器错误码、位置反馈丢失。
 *
 * 与MonitorRunning的分工：那边管的是"软件以为它在跑、实际跑不动了"，
 * 只对正在运行的电机有效；这里管的是"这个节点本身还好不好"，
 * **空闲的电机照样查**。一台停着的电机拔了线，串口上必须有动静，
 * 否则上位机分不清"电机在待命"和"电机已经不见了"。
 *
 * 不碰任何控制状态，只有FEEDBACK_LOST在速度模式下例外——
 * 那一条会让越限保护失明，必须真的停下来（见下）。
 *
 * 不看start_step/stop_step：启动和停止流程有自己的失联与错误处理，
 * 但那是"流程该怎么收场"，不是"节点还在不在"。两件事都该报，
 * 一个节点在启动途中掉线，本来就该同时看到NODE_OFFLINE和START_ABORTED。
 */
static void MonitorNodeHealth(MotorSlot *slot)
{
    uint32_t now = HAL_GetTick();
    uint8_t online = MotorOnline(&slot->motor, now);
    uint8_t feedback = FeedbackFresh(&slot->motor, now);

    /* ---- 上线 / 掉线 ---- */

    if (online != 0U && slot->health_online == 0U)
    {
        MotorManager_EventInfo info = {0};
        info.zero_valid = slot->motor.zero_valid;
        EmitEvent(MOTOR_MGR_EVENT_NODE_ONLINE, slot->motor.node_id, &info);
    }
    else if (online == 0U && slot->health_online != 0U)
    {
        /* 掉线就把零点作废。软件零点是"上电位置"这个参考基准，
         * 而掉线期间驱动器可能被重启过、也可能换了上电位置，
         * 那之后position_rev就不是同一个坐标系里的数了。
         * 继续拿着旧零点算角度，越限保护会以错误的参考判定，
         * 这比"要求重新置零"危险得多。
         *
         * 已经有两个入口替我们把这一条落到实处，不需要在下游到处补检查：
         * StartVelocity和PrepareTarget都要求zero_valid非0，所以掉线之后
         * 速度起不来、位置目标也发不出去，只能先按Z。按P进入位置保持
         * 是个例外，它不需要零点——那是"就待在这儿"，捕获的是当前位置。
         *
         * zero_position_rev一起清掉，让这个节点回到刚Init完的样子，
         * 不给"半个零点"留余地。feedback_valid**不动**：它的含义是
         * "收到过位置反馈"，掉线并没有让这句话变成假的，
         * 反馈新不新鲜由feedback_fresh单独回答。
         */
        slot->motor.zero_valid = 0U;
        slot->motor.zero_position_rev = 0.0f;

        MotorManager_EventInfo info = {0};
        info.zero_valid = 0U;
        info.last_axis_state = slot->motor.axis_state;
        EmitEvent(MOTOR_MGR_EVENT_NODE_OFFLINE, slot->motor.node_id, &info);
    }

    slot->health_online = online;

    /* ---- 驱动器错误码 ---- */

    /* 只认"变了"：同一个码持续上报不再触发，换了码（包括从有到无之后
     * 又出现）都算新信息。不复位到0是因为驱动器锁存的错误本就要报出来，
     * 清零等于把一条还没被处理的故障从视野里抹掉。
     */
    if (slot->motor.axis_error != slot->health_axis_error)
    {
        MotorManager_EventInfo info = {0};
        info.axis_error = slot->motor.axis_error;
        EmitEvent(MOTOR_MGR_EVENT_AXIS_ERROR, slot->motor.node_id, &info);
        slot->health_axis_error = slot->motor.axis_error;
    }

    /* ---- 位置反馈丢失 ---- */

    if (online != 0U && feedback == 0U && slot->health_feedback != 0U)
    {
        /* 速度模式判定和SpeedRunTripsLimit用同一条：run_requested非0
         * 且position_requested为0。位置模式下驱动器自己闭环顶着目标，
         * 越限保护本来就不参与，丢反馈只是少了一条观察，不该因此停机。
         *
         * 走TripProtectionStop而不是自己发事件：它带着触发时的角度和
         * 目标速度，也自带去抖（停止流程在跑就不重复登记），
         * 和其它两道保护上报的内容完全一致，应用层不用分两套处理。
         */
        if (slot->motor.run_requested != 0U && slot->position_requested == 0U)
        {
            TripProtectionStop(slot, MOTOR_MGR_EVENT_FEEDBACK_LOST);
        }
        else
        {
            MotorManager_EventInfo info = {0};
            info.angle_deg = OutputAngleDeg(slot);
            EmitEvent(MOTOR_MGR_EVENT_FEEDBACK_LOST, slot->motor.node_id, &info);
        }
    }

    slot->health_feedback = (online != 0U) ? feedback : 0U;
}

/* 主机链路看门狗：超时后对每台还在运行的电机登记停止。
 *
 * 只在"确实有电机在跑"时才动作：空闲时主机本来就不发命令，
 * 拿静默去判定失联，会把一台停着的机器报成故障。
 *
 * 用run_requested判断"在跑"而不是run_requested之外再记一个状态：
 * 它虽然在停止流程里会被临时置1占位，但那正是我们想要的——
 * 一台正在停止的电机，本来就该继续被这条看门狗盯着。
 */
static void ProcessHostWatchdog(void)
{
    if (host_timeout_ms == 0U) return;

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - host_alive_tick) <= host_timeout_ms) return;

    for (uint8_t i = 0U; i < node_count; i++)
    {
        if (motors[i].motor.run_requested == 0U) continue;

        /* 已经在停止流程里的由TripProtectionStop挡掉，不会重复登记，
         * 也不会重复上报——失联期间主循环每轮都走到这里，没有那层判断
         * 就会变成每轮刷一条HOST_LOST。
         */
        TripProtectionStop(&motors[i], MOTOR_MGR_EVENT_HOST_LOST);
    }
}

/* 前向声明：ProcessGroupSend定义在控制接口那一段，和它的调用点隔得较远。
 * 放在这里而不是挪函数位置，是为了让GROUP的分批发送逻辑
 * （受理、推进、收场）集中在一处，读的时候不用来回翻。
 */
static void ProcessGroupSend(void);

void MotorManager_Process(void)
{
    /* 就绪之前不接收也不发送任何CAN帧 */
    if (manager_ready == 0U) return;

    /* 先处理反馈，尽量用最新状态检查应用层的请求 */
    ReceiveMotorFrames();

    /* 节点健康排在最前面：它只回答"这个节点还在不在、好不好"，
     * 不碰任何流程状态，先报出去，后面几步在同一轮里看到的
     * 才是同一个已经宣告过的事实。节点在启动途中掉线时，
     * 顺序就是NODE_OFFLINE在前、START_ABORTED在后，读起来是因果，不是两件无关的事。
     */
    for (uint8_t i = 0U; i < node_count; i++)
    {
        MonitorNodeHealth(&motors[i]);
    }

    /* 先推进所有停止任务，再考虑启动，停止优先 */
    for (uint8_t i = 0U; i < node_count; i++)
    {
        ProcessMotorStop(&motors[i]);
    }

    for (uint8_t i = 0U; i < node_count; i++)
    {
        if (motors[i].stop_step == MOTOR_STOP_NONE)
        {
            /* 两条启动流程互斥，同时最多只有一条在推进 */
            ProcessPositionStart(&motors[i]);
            ProcessSpeedStart(&motors[i]);
        }
    }

    /* 分批发送的一组GROUP目标排在这里：停止流程已经跑过一轮，被登记的
     * 停止能挡住这一拍；而它发出去的帧在这一轮就会登记到位跟踪，
     * 紧接着的MonitorArrival看到的才是完整的状态。
     */
    ProcessGroupSend();

    /* 启停流程都处理完之后，再检查稳态运行有没有和驱动器脱节。
     * 放在最后：这一步可能清掉运行标记，让启动流程先跑完自己的判断。
     */
    for (uint8_t i = 0U; i < node_count; i++)
    {
        MonitorRunning(&motors[i]);

        /* 到位跟踪排在脱节检查之后：MonitorRunning清掉position_requested
         * 的那一轮，这里就该停止跟踪；反过来会多报一条到位事件。
         */
        MonitorArrival(&motors[i]);
    }

    /* 主机失联放在所有流程之后：先让这一轮的停止流程推进一格，
     * 上一轮登记的停止能走多远就走多远，再决定要不要新登记一次。
     * 早放一步的话，停止刚发出去就又被判一次失联，白跑一遍判断。
     */
    ProcessHostWatchdog();
}

/* ------------------------------------------------------------------
 * 节点查询
 * ------------------------------------------------------------------ */

uint8_t MotorManager_GetNodeCount(void)
{
    /* 未就绪时返回0：按GetNodeCount()遍历的调用方一台都不会碰 */
    if (manager_ready == 0U) return 0U;
    return node_count;
}

uint8_t MotorManager_GetNodeId(uint8_t index)
{
    /* 未就绪时不返回任何节点号，尤其不能返回0 */
    if (manager_ready == 0U) return MOTOR_MANAGER_INVALID_NODE;
    if (index >= node_count) return MOTOR_MANAGER_INVALID_NODE;
    return motors[index].cfg->node_id;
}

uint8_t MotorManager_IsNodeConfigured(uint8_t node_id)
{
    /* 未就绪时节点表没有绑定，任何节点都不算已配置 */
    if (manager_ready == 0U) return 0U;
    return (FindMotor(node_id, ANY_BUS_INDEX) != NULL) ? 1U : 0U;
}

uint8_t MotorManager_AnyStopPending(void)
{
    /* 未就绪时没有任何停止任务在推进 */
    if (manager_ready == 0U) return 0U;

    for (uint8_t i = 0U; i < node_count; i++)
    {
        if (motors[i].stop_step != MOTOR_STOP_NONE &&
            motors[i].stop_step != MOTOR_STOP_FAILED)
        {
            return 1U;
        }
    }
    return 0U;
}

uint8_t MotorManager_TakeHeartbeatActivity(void)
{
    uint8_t activity = heartbeat_activity;
    heartbeat_activity = 0U;
    return activity;
}

MotorManager_Result MotorManager_GetStatus(uint8_t node_id,
                                           MotorManager_Status *out)
{
    if (out == NULL) return MOTOR_MGR_REJECTED_ARG;

    /* 未就绪时不填out：节点表没有绑定，任何节点号都查不到，
     * 返回NOT_INIT而不是NODE，让调用方能区分"没初始化"和"节点号写错"。
     */
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;

    Motor_t *motor = &slot->motor;
    uint32_t now = HAL_GetTick();

    /* 每次查询都从零开始填，避免调用方复用的结构体里残留上一次的字段 */
    memset(out, 0, sizeof(*out));

    out->node_id = motor->node_id;
    out->bus_index = slot->bus_index;
    out->online = MotorOnline(motor, now) ? 1U : 0U;
    out->feedback_valid = motor->feedback_valid;
    out->feedback_fresh = FeedbackFresh(motor, now) ? 1U : 0U;
    out->zero_valid = motor->zero_valid;
    out->axis_state = motor->axis_state;
    out->axis_error = motor->axis_error;
    out->run_requested = motor->run_requested;
    out->start_pending = (slot->start_step != POS_START_NONE ||
                          slot->speed_step != SPEED_START_NONE) ? 1U : 0U;
    out->stop_pending = (slot->stop_step != MOTOR_STOP_NONE &&
                         slot->stop_step != MOTOR_STOP_FAILED) ? 1U : 0U;
    out->stop_failed = (slot->stop_step == MOTOR_STOP_FAILED) ? 1U : 0U;
    /* 原始反馈按驱动器原始含义原样给出，不在这里改符号 */
    out->position_rev = motor->position_rev;
    out->velocity_rev_s = motor->velocity_rev_s;

    /* 目标速度与实测速度一起给出来，才看得出"下发的"和"正在跑的"差多少。
     * 两个表示都带上：关节方向的那个给操作者看，电机轴那个对总线报文。
     */
    out->command_joint_rev_s = slot->speed_joint_rev_s;
    out->command_driver_rev_s = slot->speed_driver_rev_s;

    /* 输出轴角度由本模块换算，应用层不接触减速比和方向。
     * 方向同时作用于反馈和目标，不能只反转发送指令——否则方向为-1时
     * 显示出来的角度会与刚下发的目标反号，看起来像"没走到位"。
     * 换算和越限保护共用OutputAngleDeg，两处各写一遍必然有一天会对不上。
     * 算不出来时保持0：结构体已经清零，未设零点也是这个值。
     */
    float angle = OutputAngleDeg(slot);
    if (isfinite(angle))
    {
        out->angle_deg = angle;
    }

    /* 到位跟踪。目标角度是状态（记下来的），误差是算出来的——
     * 存一份误差就等于多一份会和angle_deg对不上的状态。
     */
    out->position_commanded = slot->position_commanded;
    out->position_arrived = slot->position_arrived;
    out->position_target_deg = slot->position_target_deg;

    if (slot->position_commanded != 0U && isfinite(angle))
    {
        out->position_error_deg = angle - slot->position_target_deg;
    }

    return MOTOR_MGR_ACCEPTED;
}

MotorManager_Result MotorManager_GetBusStatus(uint8_t bus_index,
                                              MotorManager_BusStatus *out)
{
    if (out == NULL || bus_index >= CAN_BUS_COUNT)
    {
        return MOTOR_MGR_REJECTED_ARG;
    }

    memset(out, 0, sizeof(*out));

    if (can_buses[bus_index] == NULL)
    {
        return MOTOR_MGR_ACCEPTED; /* started保持0，应用层据此提示未启动 */
    }

    out->started = 1U;
    out->rx_count = bus_rx_count[bus_index];
    out->rx_dropped = bus_rx_dropped[bus_index];
    out->last_unknown_id = bus_last_unknown_id[bus_index];

    FDCAN_ProtocolStatusTypeDef proto = {0};
    FDCAN_ErrorCountersTypeDef err = {0};

    if (HAL_FDCAN_GetProtocolStatus(can_buses[bus_index], &proto) != HAL_OK ||
        HAL_FDCAN_GetErrorCounters(can_buses[bus_index], &err) != HAL_OK)
    {
        return MOTOR_MGR_ACCEPTED; /* valid保持0，应用层据此提示读取失败 */
    }

    out->valid = 1U;
    out->rx_fifo_fill = HAL_FDCAN_GetRxFifoFillLevel(
        can_buses[bus_index], FDCAN_RX_FIFO0);
    out->tx_error_count = err.TxErrorCnt;
    out->rx_error_count = err.RxErrorCnt;
    out->bus_off = proto.BusOff;
    out->error_passive = proto.ErrorPassive;
    out->last_error_code = proto.LastErrorCode;

    return MOTOR_MGR_ACCEPTED;
}

/* ------------------------------------------------------------------
 * 控制接口
 * ------------------------------------------------------------------ */

/* 位置目标的前置检查：只检查和换算，不发送CAN，不让电机运动。
 * 返回MOTOR_MGR_ACCEPTED时通过target_rev输出电机轴目标转数，
 * 否则返回具体的拒绝原因，由应用层决定怎么提示。
 */
static MotorManager_Result PrepareTarget(MotorSlot *slot,
                                         float angle_deg,
                                         float *target_rev)
{
    uint32_t now = HAL_GetTick();

    if (target_rev == NULL) return MOTOR_MGR_REJECTED_ARG;

    /* 停止确认之前，任何目标都不允许下发 */
    if (slot->stop_step != MOTOR_STOP_NONE)
    {
        return MOTOR_MGR_REJECTED_STOP_PENDING;
    }

    /* 必须等启动流程确认闭环后，才能发送位置目标 */
    if (slot->start_step != POS_START_NONE)
    {
        return MOTOR_MGR_REJECTED_BUSY;
    }

    if (slot->motor.zero_valid == 0U)
    {
        return MOTOR_MGR_REJECTED_NO_ZERO;
    }

    if (slot->position_requested == 0U ||
        slot->motor.run_requested == 0U)
    {
        return MOTOR_MGR_REJECTED_NEEDS_P;
    }

    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_state != STW_STATE_CLOSED_LOOP ||
        slot->motor.axis_error != 0U)
    {
        return MOTOR_MGR_REJECTED_NOT_READY;
    }

    if (!FeedbackFresh(&slot->motor, now) ||
        !isfinite(slot->motor.position_rev))
    {
        return MOTOR_MGR_REJECTED_NO_FEEDBACK;
    }

    /* 角度限位来自该电机的固定配置，不再是全局常量。
     * 同时比较上下限而不是只比绝对值：将来某台电机配成不对称限位时
     * 也能正确挡住。
     */
    if (!isfinite(angle_deg) ||
        angle_deg < slot->cfg->min_angle_deg ||
        angle_deg > slot->cfg->max_angle_deg)
    {
        return MOTOR_MGR_REJECTED_RANGE;
    }

    /* 零点和减速比也必须有效，才能进行单位换算 */
    if (!isfinite(slot->motor.zero_position_rev) ||
        !isfinite(slot->cfg->gear_ratio) || slot->cfg->gear_ratio <= 0.0f)
    {
        return MOTOR_MGR_REJECTED_CONFIG;
    }

    /* 输出轴目标角度换算成电机轴转数：
     *   电机轴目标 = 软件零点 + 方向 × 输出轴角度 × 减速比 ÷ 360
     * 方向乘在这里，与GetStatus里反馈换算用的方向是同一个，
     * 保证"发出去的角度"和"读回来的角度"在同一套符号下。
     */
    *target_rev = slot->motor.zero_position_rev
                + slot->cfg->direction * angle_deg *
                  slot->cfg->gear_ratio / 360.0f;

    if (!isfinite(*target_rev))
    {
        return MOTOR_MGR_REJECTED_TARGET;
    }

    return MOTOR_MGR_ACCEPTED;
}

MotorManager_Result MotorManager_StartPosition(uint8_t node_id)
{
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;

    uint32_t now = HAL_GetTick();

    /* 停止确认之前不允许重新启动，避免和停止流程抢状态 */
    if (slot->stop_step != MOTOR_STOP_NONE)
    {
        return MOTOR_MGR_REJECTED_STOP_PENDING;
    }

    /* 启动流程占用中或已经在运行，都要先退出闭环 */
    if (slot->start_step != POS_START_NONE ||
        slot->motor.run_requested != 0U)
    {
        return MOTOR_MGR_REJECTED_BUSY;
    }

    /* 位置模式首次启动必须从“全新的IDLE”开始，避免沿用驱动器里的残留状态 */
    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_state != STW_STATE_IDLE ||
        slot->motor.axis_error != 0U)
    {
        return MOTOR_MGR_REJECTED_NOT_FRESH_IDLE;
    }

    if (!FeedbackFresh(&slot->motor, now) ||
        !isfinite(slot->motor.position_rev) ||
        !isfinite(slot->motor.velocity_rev_s))
    {
        return MOTOR_MGR_REJECTED_NO_FEEDBACK;
    }

    /* 还在转就先等它停：此时捕获的保持位置会是一个正在变化的值 */
    if (fabsf(slot->motor.velocity_rev_s) > MOTOR_STOPPED_REV_S)
    {
        return MOTOR_MGR_REJECTED_MOVING;
    }

    /* 捕获当前位置作为保持目标；真正把它发给驱动器在POS_START_TARGET步，
     * 那一步会重新读一次位置，避免用到这里已经过时的值。
     */
    slot->start_hold_rev = slot->motor.position_rev;
    slot->start_step = POS_START_VELOCITY;
    slot->start_step_tick = now;

    /* 总超时从"接受请求"这一刻起算。后面无论重试多少次、切多少步，
     * 都不再动这个时间戳。
     */
    slot->start_begin_tick = now;

    /* 从登记任务起就占用运行流程，禁止中途置零或切速度模式。
     * 这些是请求标记，不代表驱动器已经进入闭环。
     */
    slot->motor.run_requested = 1U;
    slot->position_requested = 1U;

    return MOTOR_MGR_ACCEPTED;
}

MotorManager_Result MotorManager_StartVelocity(uint8_t node_id,
                                               float velocity_rev_s)
{
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;
    if (!isfinite(velocity_rev_s)) return MOTOR_MGR_REJECTED_ARG;

    /* 速度上限来自该电机的固定配置，单位仍是电机轴转/秒。
     * 超限直接拒绝、一帧不发：静默截断会让操作者以为电机在按他给的速度转。
     * 方向只有±1，取绝对值比较即可，不必区分符号。
     */
    if (fabsf(velocity_rev_s) > slot->cfg->max_velocity_rev_s)
    {
        return MOTOR_MGR_REJECTED_SPEED_LIMIT;
    }

    if (slot->stop_step != MOTOR_STOP_NONE)
    {
        return MOTOR_MGR_REJECTED_STOP_PENDING;
    }

    /* 位置模式下必须先退出闭环，速度模式才能接管 */
    if (slot->position_requested != 0U)
    {
        return MOTOR_MGR_REJECTED_POSITION_MODE;
    }

    /* 位置或速度启动还没走完时，不允许插入新的启动任务 */
    if (slot->start_step != POS_START_NONE ||
        slot->speed_step != SPEED_START_NONE)
    {
        return MOTOR_MGR_REJECTED_BUSY;
    }

    /* 在线检查：失联时驱动器状态未知，既不能启动也不能调速。
     * 放在轴错误检查之前——失联时axis_error只是最后一次缓存，不可信。
     */
    if (!MotorOnline(&slot->motor, HAL_GetTick()))
    {
        return MOTOR_MGR_REJECTED_OFFLINE;
    }

    /* 有锁存错误时直接给速度不会被执行，先退出闭环再重来 */
    if (slot->motor.axis_error != 0U)
    {
        return MOTOR_MGR_REJECTED_AXIS_ERROR;
    }

    /* 已经在速度模式运行：只更新速度，不重走整段启动流程。
     * 这条路径不再查零点：进得来就说明启动时查过了，而SetZero要求
     * run_requested为0，运行期间零点不可能被清掉。
     */
    if (slot->motor.run_requested != 0U)
    {
        float driver_rev_s = slot->cfg->direction * velocity_rev_s;
        HAL_StatusTypeDef status = Motor_SetVelocity(
            slot->can, slot->motor.node_id, driver_rev_s);

        /* 队列满说明新速度没发出去，电机仍按旧速度转，必须如实返回 */
        if (status == HAL_BUSY) return MOTOR_MGR_REJECTED_TX_BUSY;
        if (status != HAL_OK) return MOTOR_MGR_REJECTED_TX_ERROR;

        /* 发送成功才记录：这两个值是"已下发"的快照，不是"用户想要"的意图。
         * 发失败时留着旧值，后面的事件才不会报一个从没发出去的速度。
         *
         * 这条路径直接用返回值定成败，没有"待发送"这一步：帧在同一句话里
         * 就发出去了，不存在"接受了但还没发"的中间状态。
         */
        slot->speed_joint_rev_s = velocity_rev_s;
        slot->speed_driver_rev_s = driver_rev_s;

        return MOTOR_MGR_ACCEPTED_UPDATED;
    }

    /* 速度命令本身没有边界，驱动器会一直按最后一条转下去。
     * 软件这边唯一的刹车判据是"输出轴角度越过配置限位"，而角度是相对
     * 软件零点算的——没有零点就没有可信角度，越限保护形同虚设。
     * 所以速度模式也要先设零点，和位置模式拉齐。
     * 放在启动路径而不是运行中调速路径：零点运行期间清不掉（见上）。
     */
    if (slot->motor.zero_valid == 0U)
    {
        return MOTOR_MGR_REJECTED_NO_ZERO;
    }

    /* 接受请求只写"待发送"，不写"已下发"记录：这一刻一帧都还没发出去。
     * 记录要等到SET_VELOCITY那一步真的入队成功才落笔——否则队列满到总超时
     * 时，GetStatus会报出一个从没上过总线的目标速度。
     */
    slot->speed_pending_joint_rev_s = velocity_rev_s;
    slot->speed_pending_driver_rev_s = slot->cfg->direction * velocity_rev_s;
    slot->speed_step = SPEED_START_CLEAR_ERRORS;
    slot->speed_step_tick = HAL_GetTick();

    /* 总超时从"接受请求"这一刻起算，重试和步骤切换都不刷新它 */
    slot->speed_begin_tick = slot->speed_step_tick;

    /* 和位置启动一样，登记时就占用运行流程：
     * 期间禁止置零或切位置模式，直到确认退出闭环。
     */
    slot->motor.run_requested = 1U;

    return MOTOR_MGR_ACCEPTED;
}

MotorManager_Result MotorManager_SetZero(uint8_t node_id)
{
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;

    if (slot->stop_step != MOTOR_STOP_NONE)
    {
        return MOTOR_MGR_REJECTED_STOP_PENDING;
    }

    /* 在线检查必须放在IDLE判断之前：失联时axis_state只是最后一次缓存，
     * 不能拿它当"驱动器现在处于IDLE"。零点只能建立在可信的当前位置上。
     */
    if (!MotorOnline(&slot->motor, HAL_GetTick()))
    {
        return MOTOR_MGR_REJECTED_OFFLINE;
    }

    if (slot->motor.run_requested != 0U ||
        slot->motor.axis_state != STW_STATE_IDLE)
    {
        return MOTOR_MGR_REJECTED_RUNNING;
    }

    if (!FeedbackFresh(&slot->motor, HAL_GetTick()) ||
        !isfinite(slot->motor.position_rev))
    {
        return MOTOR_MGR_REJECTED_NO_FEEDBACK;
    }

    if (!isfinite(slot->motor.velocity_rev_s) ||
        fabsf(slot->motor.velocity_rev_s) > MOTOR_STOPPED_REV_S)
    {
        return MOTOR_MGR_REJECTED_MOVING;
    }

    /* 软件零点只改变显示基准，不触发驱动器校准，也不发CAN。 */
    slot->motor.zero_position_rev = slot->motor.position_rev;
    slot->motor.zero_valid = 1U;

    return MOTOR_MGR_ACCEPTED;
}

MotorManager_Result MotorManager_SetPosition(uint8_t node_id, float angle_deg)
{
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;

    float target_rev;
    MotorManager_Result prepared = PrepareTarget(slot, angle_deg, &target_rev);

    /* 检查不通过时立即返回，绝不发送目标 */
    if (prepared != MOTOR_MGR_ACCEPTED) return prepared;

    HAL_StatusTypeDef status = Motor_SetPosition(
        slot->can, slot->motor.node_id, target_rev);

    /* 队列满时目标根本没发出去，要如实要求重发，不能当成功 */
    if (status == HAL_BUSY) return MOTOR_MGR_REJECTED_TX_BUSY;
    if (status != HAL_OK) return MOTOR_MGR_REJECTED_TX_ERROR;

    /* 登记到位跟踪必须排在这一行之后。放在前面的话，帧没发出去时
     * 也会开始计时，三秒后报一条"没到位"——而驱动器压根不知道要去哪。
     */
    StartArrivalTracking(slot, angle_deg, HAL_GetTick());

    return MOTOR_MGR_ACCEPTED_SENT;
}

MotorManager_GroupOutcome MotorManager_SetGroupPositions(
    const MotorManager_GroupTarget *targets,
    uint8_t count,
    MotorManager_Result *fail_reason,
    uint8_t *fail_index,
    uint8_t *sent_count)
{
    if (fail_reason != NULL) *fail_reason = MOTOR_MGR_REJECTED_ARG;
    if (fail_index != NULL) *fail_index = 0U;
    if (sent_count != NULL) *sent_count = 0U;

    if (manager_ready == 0U)
    {
        if (fail_reason != NULL) *fail_reason = MOTOR_MGR_REJECTED_NOT_INIT;
        return MOTOR_MGR_GROUP_REJECTED;
    }

    if (targets == NULL || count == 0U || count > node_count)
    {
        return MOTOR_MGR_GROUP_REJECTED;
    }

    /* 上一组还在发的时候不受理新的一组。
     * 两组交错会让"这一台属于哪一组"失去意义，进度上报也就没意义了。
     * 排在参数检查之后、整组检查之前：参数错误是调用方写错了程序，
     * 该立刻知道；BUSY是运行时状态，晚一步问就是另一个答案。
     */
    if (group_send.active != 0U)
    {
        if (fail_reason != NULL) *fail_reason = MOTOR_MGR_REJECTED_GROUP_BUSY;
        return MOTOR_MGR_GROUP_REJECTED;
    }

    /* 重复节点检查必须在发送任何帧之前完成，而且要在这里做而不是只靠应用层：
     * 同一节点出现两次时目标含义不明确，还会让一条指令对同一台电机发两帧。
     * 整组拒绝、一帧不发，sent_count保持0。
     */
    for (uint8_t i = 0U; i < count; i++)
    {
        for (uint8_t j = (uint8_t)(i + 1U); j < count; j++)
        {
            if (targets[i].node_id == targets[j].node_id)
            {
                if (fail_reason != NULL)
                {
                    *fail_reason = MOTOR_MGR_REJECTED_DUPLICATE;
                }
                if (fail_index != NULL) *fail_index = j;
                return MOTOR_MGR_GROUP_REJECTED;
            }
        }
    }

    /* 第一阶段：检查整组目标，不发送任何CAN。
     * 任意一台不满足条件，本条指令就一台都不发。
     *
     * 换算出来的目标转数在这里**丢掉不用**，每帧真正发送时会重算一次。
     * 存下来用的话，一个在受理时合法、发送时已经不合法（掉线作废零点、
     * 期间登记了停止）的目标会绕过那套检查直接上总线。
     * PrepareTarget又要求出参非空，所以借一个临时量接着。
     */
    float scratch_rev = 0.0f;

    for (uint8_t i = 0U; i < count; i++)
    {
        MotorSlot *slot = FindMotor(targets[i].node_id, ANY_BUS_INDEX);
        if (slot == NULL)
        {
            if (fail_reason != NULL) *fail_reason = MOTOR_MGR_REJECTED_NODE;
            if (fail_index != NULL) *fail_index = i;
            return MOTOR_MGR_GROUP_REJECTED;
        }

        MotorManager_Result prepared =
            PrepareTarget(slot, targets[i].angle_deg, &scratch_rev);

        if (prepared != MOTOR_MGR_ACCEPTED)
        {
            if (fail_reason != NULL) *fail_reason = prepared;
            if (fail_index != NULL) *fail_index = i;
            return MOTOR_MGR_GROUP_REJECTED;
        }
    }

    /* 第二阶段：受理，**一帧都不发**。
     *
     * 真正的发送交给ProcessGroupSend按固定节拍推进。为什么不一口气发完：
     * 发送FIFO只有3格，连着发的第4帧必然撞上队列满，整组超过3台就必然
     * 只发出去3台——这正是"GROUP 8:5 1:-5"在四台以上会缺台的原因。
     *
     * 存节点号和角度，不存上面算好的target_rev：发送要跨好几个主循环周期，
     * 这几毫秒里节点可能掉线、零点可能被作废，存下来的旧目标转数会绕过
     * 那一整套检查。每帧发送前用同一个PrepareTarget重算，才算真的"现算现发"。
     */
    group_send.count = count;
    group_send.next = 0U;
    group_send.sent = 0U;
    group_send.begin_tick = HAL_GetTick();
    group_send.attempt_tick = group_send.begin_tick;
    group_send.active = 1U;

    for (uint8_t i = 0U; i < count; i++)
    {
        group_send.node_id[i] = targets[i].node_id;
        group_send.angle_deg[i] = targets[i].angle_deg;
    }

    /* 受理时三个出参保持函数开头的0：此刻确实一帧都没发，
     * 没有"第几台失败了"可报。进度看GroupSendProgress，
     * 结果看GROUP_SENT/GROUP_INCOMPLETE事件。
     */
    return MOTOR_MGR_GROUP_SENDING;
}

/* 结束当前这一组并送出结果事件。
 * sent已经追上count就是整组发完，否则是提前收场：
 * stuck_node是卡住的那一台，reason是卡住的原因。
 * 两种情况下active都会被清掉，后面才能受理新的一组。
 */
static void FinishGroupSend(uint8_t stuck_node, MotorManager_Result reason)
{
    MotorManager_EventInfo info = {0};
    info.group_sent = group_send.sent;
    info.group_total = group_send.count;

    MotorManager_Event event;
    uint8_t event_node;

    if (group_send.sent >= group_send.count)
    {
        /* 整组发完：没有卡住的节点，reject_reason保持0 */
        event = MOTOR_MGR_EVENT_GROUP_SENT;
        event_node = MOTOR_MANAGER_INVALID_NODE;
    }
    else
    {
        event = MOTOR_MGR_EVENT_GROUP_INCOMPLETE;
        event_node = stuck_node;
        info.reject_reason = (uint8_t)reason;
    }

    group_send.active = 0U;
    EmitEvent(event, event_node, &info);
}

/* 把正在发送的那一组往前推一格。MotorManager_Process每轮调用一次。
 *
 * 一拍最多发一帧。那个2毫秒是节拍上限不是延时补偿：队列已经空了也不提前
 * 发第二帧，否则一有空格就连着塞满，等于把分批又变回一口气。
 */
static void ProcessGroupSend(void)
{
    if (group_send.active == 0U) return;

    uint32_t now = HAL_GetTick();

    /* 总超时：队列持续满时也要有个了断。不设的话这一组会永远占着，
     * 后面每一条GROUP都被GROUP_BUSY挡回去，看上去像卡死了。
     */
    if ((uint32_t)(now - group_send.begin_tick) >= GROUP_SEND_TOTAL_MS)
    {
        FinishGroupSend(group_send.node_id[group_send.next],
                        MOTOR_MGR_REJECTED_TX_BUSY);
        return;
    }

    if ((uint32_t)(now - group_send.attempt_tick) < GROUP_SEND_INTERVAL_MS)
    {
        return;
    }
    group_send.attempt_tick = now;

    uint8_t index = group_send.next;
    MotorSlot *slot = FindMotor(group_send.node_id[index], ANY_BUS_INDEX);

    /* 从受理到这一帧真正发出之间隔了几毫秒，现场可能已经变了：
     * 有人登记了停止、节点掉线作废了零点、驱动器报了错。
     * 用与受理时**完全相同**的PrepareTarget再判一次，不通过就整组到此为止——
     * 剩下的目标在一个已经变了的现场里继续发没有意义。
     *
     * 这也是为什么不把受理时算好的目标转数存下来直接用：那样这些
     * 变化就全被绕过去了，等于拿着几毫秒前的旧结论往总线上发。
     */
    float target_rev = 0.0f;
    MotorManager_Result ready =
        (slot != NULL)
        ? PrepareTarget(slot, group_send.angle_deg[index], &target_rev)
        : MOTOR_MGR_REJECTED_NODE;

    if (ready != MOTOR_MGR_ACCEPTED)
    {
        FinishGroupSend(group_send.node_id[index], ready);
        return;
    }

    HAL_StatusTypeDef status = Motor_SetPosition(
        slot->can, slot->motor.node_id, target_rev);

    if (status == HAL_BUSY)
    {
        /* 队列满只是这一拍没轮上，本帧没出去。下标不动，下一拍原样再试，
         * 总超时兜底。这与启动/停止流程里TX_BUSY重试的取舍一致。
         */
        return;
    }

    if (status != HAL_OK)
    {
        /* 真失败：重发也不会成功，整组就此收场，不拖着剩下的目标空转 */
        FinishGroupSend(group_send.node_id[index],
                        MOTOR_MGR_REJECTED_TX_ERROR);
        return;
    }

    /* 每台各自计时：GROUP里的目标可能长短不一，共用一个起点的话
     * 走得近的那台刚到，走得远的那台就已经快到超时了。
     * 登记必须排在发送成功之后，与单台SetPosition一致——
     * 帧没出去就没有目标可言，跟着等会等来一条假超时。
     */
    StartArrivalTracking(slot, group_send.angle_deg[index], now);

    group_send.sent++;
    group_send.next++;

    if (group_send.next >= group_send.count)
    {
        FinishGroupSend(MOTOR_MANAGER_INVALID_NODE, MOTOR_MGR_ACCEPTED);
    }
}

uint8_t MotorManager_GroupSendProgress(uint8_t *sent, uint8_t *total)
{
    if (sent != NULL) *sent = group_send.sent;
    if (total != NULL) *total = group_send.count;
    return group_send.active;
}

MotorManager_Result MotorManager_RequestStop(uint8_t node_id)
{
    /* 未就绪时没有可用的总线句柄，发送会踩空指针，只能拒绝。
     * 但这里刻意不做在线检查：节点已配置就允许尝试停止，
     * 失联时也要能试着让它停下来。
     *
     * 登记照样受理，真正的发送在ProcessMotorStop里另有一道判断：
     * 从没收到过心跳的节点（配置表里的预留条目）一帧都不发，
     * 登记在这边等到总超时、由STOP_UNCONFIRMED如实报出来。
     */
    if (manager_ready == 0U) return MOTOR_MGR_REJECTED_NOT_INIT;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return MOTOR_MGR_REJECTED_NODE;

    /* 位置和速度两条启动流程都要立即取消：
     * 不取消的话，已经登记的步骤会在IDLE之后继续把电机重新开起来。
     */
    slot->start_step = POS_START_NONE;
    slot->speed_step = SPEED_START_NONE;

    /* 这次目标同样作废。要在下面那个"已在停止中就直接返回"之前清：
     * 重复请求停止也会走到这里，放到后面的话第二次请求就清不掉了。
     * 停下来的过程中电机是"被命令停下"的，不该再报"没到位"或"被推走"。
     */
    ClearArrivalTracking(slot);

    /* 重复请求不会不断延长当前任务的超时时间 */
    if (slot->stop_step != MOTOR_STOP_NONE &&
        slot->stop_step != MOTOR_STOP_FAILED)
    {
        return MOTOR_MGR_ACCEPTED_ALREADY;
    }

    /* 在确认退出闭环前，保持运行流程被占用 */
    slot->motor.run_requested = 1U;

    slot->stop_step = MOTOR_STOP_SEND;
    slot->stop_begin_tick = HAL_GetTick();

    /* 让主循环第一次检查时可以立即尝试发送 */
    slot->stop_attempt_tick = slot->stop_begin_tick - 20U;

    return MOTOR_MGR_ACCEPTED;
}

uint8_t MotorManager_RequestStopAll(void)
{
    /* 未就绪时一台都不登记 */
    if (manager_ready == 0U) return 0U;

    uint8_t scheduled = 0U;

    for (uint8_t i = 0U; i < node_count; i++)
    {
        if (MotorManager_RequestStop(motors[i].motor.node_id) ==
            MOTOR_MGR_ACCEPTED)
        {
            scheduled++;
        }
    }

    return scheduled;
}

/* ------------------------------------------------------------------
 * 主机链路看门狗
 * ------------------------------------------------------------------ */

void MotorManager_SetHostTimeout(uint32_t timeout_ms)
{
    host_timeout_ms = timeout_ms;

    /* 重置计时：启用这个动作本身不算一次"失联"。
     * 不重置的话，开机时host_alive_tick还是0，一启用就立刻超时，
     * 表现成"刚打开看门狗就自己停了一次车"。
     */
    host_alive_tick = HAL_GetTick();
}

uint32_t MotorManager_GetHostTimeout(void)
{
    return host_timeout_ms;
}

void MotorManager_NotifyHostAlive(void)
{
    host_alive_tick = HAL_GetTick();
}

HAL_StatusTypeDef MotorManager_DiagClearErrors(uint8_t node_id)
{
    /* 未就绪时一帧不发 */
    if (manager_ready == 0U) return HAL_ERROR;

    MotorSlot *slot = FindMotor(node_id, ANY_BUS_INDEX);
    if (slot == NULL) return HAL_ERROR;

    /* 刻意不做任何状态检查：这个接口只用来压CAN发送队列这一层 */
    return Motor_ClearErrors(slot->can, slot->motor.node_id);
}
