#ifndef MOTOR_MANAGER_H
#define MOTOR_MANAGER_H

#include "stm32h7xx_hal.h"
#include "motor_config.h"

/* 电机管理模块：持有电机配置表和各节点运行数据，负责在线判断、反馈有效性、
 * 位置/速度启停状态机、CAN反馈收发与按节点分发、运行期异常监测。
 *
 * 分层约定：
 *   - 本模块不调用UART，不依赖串口句柄，不格式化日志。所有需要展示的结果
 *     通过"同步返回值"或"事件回调"交给应用层，由应用层决定怎么打印。
 *   - 电机结构体由本模块持有。外部只能通过查询接口拿到状态副本，
 *     不存在可修改内部状态的指针或全局变量。
 *   - 控制接口的同步返回值只表示"请求是否被受理及原因"，
 *     不代表电机已经运动、已经停止或对方已经收到。
 *   - 异步结果（POSITION READY、IDLE CONFIRMED、启动超时等）通过事件回调上报。
 *
 * 事件回调由MotorManager_Process在主循环上下文同步调用，
 * 因此回调里只应做非阻塞输出，不要阻塞、不要再回调本模块的控制接口。
 *
 * 配置与运行状态分离：固定参数（节点ID、CAN通道、减速比、方向、角度限位、
 * 速度上限）放在motor_config.c的配置表里，本模块只读取；软件零点、反馈、
 * 启停进度等运行状态由本模块私有持有。
 *
 * 本模块不在运行时增删节点，也不引入关节编号映射，对外仍以节点ID寻址。
 * 默认配置：节点8在FDCAN1（bus_index=0），节点1在FDCAN2（bus_index=1）。
 *
 * 启动流程有总超时：位置和速度启动都从"接受请求"起计时，当前取3000ms，
 * 队列满重试和步骤切换都不会刷新它。超时后取消启动、走现有停止流程，
 * 并以MOTOR_MGR_ABORT_TOTAL_TIMEOUT通过事件回调报告原因。
 * 闭环确认阶段另有独立的1500ms阶段性超时，两者同时生效。
 */

/* 配置表容量上限，应用层用它给"一次涉及多台电机"的数组定长。 */
#define MOTOR_MANAGER_MAX_NODES 8U

/* 两条CAN总线：下标0对应FDCAN1，下标1对应FDCAN2。 */
#define MOTOR_MANAGER_BUS_COUNT 2U

/* 未配置的节点号。查询接口用它表示"没有这个节点"。 */
#define MOTOR_MANAGER_INVALID_NODE 0xFFU

/* 控制接口返回值：先列已受理，再列各类拒绝原因。
 * 应用层据此选择提示文字，不要把"已受理"写成"已完成"。 */
typedef enum
{
    /* ---------- 已受理 ---------- */
    MOTOR_MGR_ACCEPTED = 0,        /* 通用：请求已登记，后续进度见事件回调 */
    MOTOR_MGR_ACCEPTED_UPDATED,    /* 运行中直接更新速度，速度帧已入队 */
    MOTOR_MGR_ACCEPTED_SENT,       /* 位置目标已入队 */
    MOTOR_MGR_ACCEPTED_ALREADY,    /* 停止任务已在处理中，本次未重复登记 */

    /* ---------- 拒绝：未产生任何CAN发送 ---------- */
    MOTOR_MGR_REJECTED_NOT_INIT,      /* 管理模块未就绪：初始化失败或尚未调用Init */
    MOTOR_MGR_REJECTED_NODE,          /* 节点号不在配置表中 */
    MOTOR_MGR_REJECTED_ARG,           /* 入参非法（空指针、非有限浮点数等） */
    MOTOR_MGR_REJECTED_DUPLICATE,     /* 同一次GROUP里同一节点出现多次 */
    MOTOR_MGR_REJECTED_STOP_PENDING,  /* 停止未确认，此时只允许再次请求停止 */
    MOTOR_MGR_REJECTED_OFFLINE,       /* 无近期心跳 */
    MOTOR_MGR_REJECTED_BUSY,          /* 已有启动流程在推进，或已处于运行状态 */
    MOTOR_MGR_REJECTED_RUNNING,       /* 仍在运行，必须先退出闭环 */
    MOTOR_MGR_REJECTED_POSITION_MODE, /* 位置模式占用中，速度模式需先退出闭环 */
    MOTOR_MGR_REJECTED_NOT_FRESH_IDLE,/* 心跳/状态/错误不满足"全新IDLE"条件 */
    MOTOR_MGR_REJECTED_AXIS_ERROR,    /* 驱动器上报锁存错误 */
    MOTOR_MGR_REJECTED_NO_FEEDBACK,   /* 位置反馈缺失或已过期 */
    MOTOR_MGR_REJECTED_MOVING,        /* 电机仍在转动 */
    MOTOR_MGR_REJECTED_NO_ZERO,       /* 未设置软件零点 */
    MOTOR_MGR_REJECTED_NEEDS_P,       /* 尚未按P进入位置保持 */
    MOTOR_MGR_REJECTED_NOT_READY,     /* 位置控制未就绪（未闭环或失联） */
    MOTOR_MGR_REJECTED_RANGE,         /* 目标超出该电机配置的角度限位 */
    MOTOR_MGR_REJECTED_SPEED_LIMIT,   /* 速度超过该电机配置的速度上限 */
    MOTOR_MGR_REJECTED_CONFIG,        /* 减速比等配置无效，无法换算 */
    MOTOR_MGR_REJECTED_TARGET,        /* 换算后的目标不是有限数 */
    MOTOR_MGR_REJECTED_TX_BUSY,       /* CAN发送队列满，本帧没发出去，可重发 */
    MOTOR_MGR_REJECTED_TX_ERROR,      /* CAN发送失败，重发不会成功 */
} MotorManager_Result;

/* 启动流程被取消的原因。
 * 随MOTOR_MGR_EVENT_*_START_ABORTED给出，也随超时事件
 * MOTOR_MGR_EVENT_*_START_TIMEOUT给出，便于区分是哪种超时。
 */
typedef enum
{
    MOTOR_MGR_ABORT_HEARTBEAT_OR_ERROR = 0, /* 启动期间失联或出现轴错误 */
    MOTOR_MGR_ABORT_NOT_IDLE,               /* 进入闭环前驱动器不在IDLE */
    MOTOR_MGR_ABORT_POSITION_NOT_STABLE,    /* 写初始目标前位置不稳 */
    MOTOR_MGR_ABORT_INVALID_STEP,           /* 流程进入未定义步骤 */
    MOTOR_MGR_ABORT_TOTAL_TIMEOUT,          /* 整条启动流程超过总超时 */
    MOTOR_MGR_ABORT_CLOSED_LOOP_TIMEOUT,    /* 等待闭环确认的阶段性超时 */
} MotorManager_AbortReason;

/* 运行期软件释放运行标记的原因，随MOTOR_MGR_EVENT_RUN_RELEASED给出。 */
typedef enum
{
    MOTOR_MGR_RELEASE_AXIS_ERROR = 0, /* 驱动器上报错误 */
    MOTOR_MGR_RELEASE_HEARTBEAT_LOST, /* 心跳超时，驱动器状态未知 */
    MOTOR_MGR_RELEASE_LEFT_CLOSED_LOOP, /* 自行退出了闭环 */
} MotorManager_ReleaseReason;

/* 异步事件。全部在主循环上下文由事件回调送出。 */
typedef enum
{
    /* 位置启动流程 */
    MOTOR_MGR_EVENT_POSITION_READY = 0,     /* 已确认进入闭环，可以发目标 */
    MOTOR_MGR_EVENT_POSITION_START_ABORTED, /* 启动中途取消，原因见abort_reason */
    MOTOR_MGR_EVENT_POSITION_START_TIMEOUT, /* 等待闭环确认超时 */
    MOTOR_MGR_EVENT_POSITION_START_TX_FAIL, /* 启动帧发送失败 */

    /* 速度启动流程 */
    MOTOR_MGR_EVENT_SPEED_READY,            /* 已确认闭环且目标速度已入队 */
    MOTOR_MGR_EVENT_SPEED_START_ABORTED,
    MOTOR_MGR_EVENT_SPEED_START_TIMEOUT,
    MOTOR_MGR_EVENT_SPEED_START_TX_FAIL,

    /* 停止流程 */
    MOTOR_MGR_EVENT_STOP_SCHEDULED,         /* 停止流程已登记 */
    MOTOR_MGR_EVENT_STOP_ALREADY_PENDING,   /* 停止流程已在处理中 */
    MOTOR_MGR_EVENT_IDLE_ENQUEUED,          /* IDLE帧已入队 */
    MOTOR_MGR_EVENT_IDLE_CONFIRMED,         /* 已收到新的IDLE心跳，停止完成 */
    MOTOR_MGR_EVENT_STOP_UNCONFIRMED,       /* 停止超时未确认，只能重试 */
    MOTOR_MGR_EVENT_STOP_INVALID_STEP,      /* 停止流程进入未定义步骤 */

    /* 运行期监测 */
    MOTOR_MGR_EVENT_RUN_RELEASED,           /* 与驱动器脱节，软件释放运行标记 */
} MotorManager_Event;

/* 事件负载。未使用到的字段一律为0。 */
typedef struct
{
    uint8_t node_id;         /* 事件相关节点ID */
    uint8_t abort_reason;    /* MotorManager_AbortReason，启动取消事件使用 */
    uint8_t release_reason;  /* MotorManager_ReleaseReason，运行释放事件使用 */
    uint8_t last_axis_state; /* 最后已知的驱动器状态，RUN_RELEASED使用 */

    /* 已下发的目标速度，单位：电机轴转/秒，SPEED_READY使用。
     * 两个字段是有意分开的，方向为-1时符号相反，不要混用：
     *   velocity_rev_s        用户请求的原值，正负号是关节正方向，
     *                         应用层提示正转/反转用它；
     *   velocity_driver_rev_s 乘过配置方向后实际发给驱动器的值，
     *                         查总线报文或对照驱动器回显时用它。
     * 方向为+1（默认配置）时两者相等。
     */
    float   velocity_rev_s;
    float   velocity_driver_rev_s;
} MotorManager_EventInfo;

/* 事件回调。在主循环上下文同步执行，实现里只做非阻塞输出。 */
typedef void (*MotorManager_EventCallback)(MotorManager_Event event,
                                           const MotorManager_EventInfo *info,
                                           void *user);

/* 状态副本。查询接口按值返回，调用方拿到的是快照，改它不影响电机管理模块。 */
typedef struct
{
    uint8_t  node_id;        /* 节点ID（与驱动器心跳里的节点号一致） */
    uint8_t  bus_index;      /* 所在CAN总线：0=FDCAN1，1=FDCAN2 */
    uint8_t  online;         /* 1=心跳有效且未超时 */
    uint8_t  feedback_valid; /* 1=收到过位置反馈（不代表新鲜） */
    uint8_t  feedback_fresh; /* 1=位置反馈在超时时间内 */
    uint8_t  zero_valid;     /* 1=软件零点已设置 */
    uint8_t  axis_state;     /* 驱动器最近一次心跳上报的实际状态 */
    uint32_t axis_error;     /* 驱动器最近一次心跳上报的错误码 */
    uint8_t  run_requested;  /* 1=软件请求它运行。**只是请求标记，不是运动事实** */
    uint8_t  start_pending;  /* 1=位置或速度启动流程正在推进 */
    uint8_t  stop_pending;   /* 1=停止流程正在等待确认 */
    uint8_t  stop_failed;    /* 1=停止超时未确认，此后只允许重试停止 */
    float    position_rev;   /* 电机轴累计转数 */
    float    velocity_rev_s; /* 电机轴转/秒，这是驱动器反馈回来的实际转速 */

    /* 软件记录的**目标**速度，与上面的velocity_rev_s（实际转速）是两回事：
     * 一个是"让它转多快"，一个是"它正在转多快"，跑没跑到位要看两个的差。
     *
     * 单位都是**电机轴转/秒**（不是输出轴转速：减速比为8时，这里写2表示
     * 输出轴0.25转/秒，换算到输出轴还要再除以减速比）。两个字段只差方向：
     *   command_joint_rev_s   按**关节正方向**定的符号，即操作者请求的那个数；
     *   command_driver_rev_s  按**驱动器方向**，即真正写进CAN报文里的那个数。
     * 方向配置为-1时两者符号相反，所以不能拿其中一个去比对另一个。
     *
     * 语义是"**最后一次确实入队成功的目标**"：
     *   - 只在速度帧真的发出去了才更新。启动请求被接受时只记"待发送"，
     *     若队列一直满到总超时，这里保持旧值不动，不会报出没上过总线的速度；
     *   - 启动流程中途那帧保护性的零速度不算目标，不写进来；
     *   - **停止之后不清零**，仍保留停机前那次数值——停机发的是IDLE状态命令，
     *     不是零速度命令，保留历史比抹掉它更容易排查问题；
     *   - 从未成功下发过目标速度时为0。
     *
     * 它不是"当前生效的目标"，更不是"电机在不在转"的答案。要判断运动状态
     * 得看下面这张表，任何单独一个字段都不够：
     *
     *   要判断什么          看什么
     *   ------------------  --------------------------------------
     *   软件是否请求运行     run_requested（只是请求标记，不是事实）
     *   驱动器是否进入闭环   新鲜心跳里的 axis_state
     *   电机是否实际转动     新鲜的 velocity_rev_s 加上合理的零速阈值
     *   停止流程是否确认完成  停止确认事件与停止状态（stop_pending/stop_failed）
     */
    float    command_joint_rev_s;
    float    command_driver_rev_s;
    /* 相对软件零点的输出轴角度，单位：度，已按配置方向换算：
     *   角度 = 方向 × (电机轴反馈转数 − 软件零点转数) × 360 ÷ 减速比
     * position_rev保留驱动器原始符号，不因方向配置而改变。
     */
    float    angle_deg;
} MotorManager_Status;

/* 总线诊断副本。只读寄存器，不发送任何帧。 */
typedef struct
{
    uint8_t  started;         /* 1=该总线已由管理模块接管 */
    uint8_t  valid;           /* 1=协议状态和错误计数读取成功 */
    uint32_t rx_count;        /* 收到的帧总数 */
    uint32_t rx_dropped;      /* 因节点号未配置而丢弃的帧数 */
    uint32_t last_unknown_id; /* 最近一个未配置的节点号 */
    uint32_t rx_fifo_fill;    /* 当前接收FIFO占用 */
    uint32_t tx_error_count;  /* 发送错误计数TEC */
    uint32_t rx_error_count;  /* 接收错误计数REC */
    uint32_t bus_off;         /* 1=总线关闭（保持HAL的位宽，避免隐式窄化） */
    uint32_t error_passive;   /* 1=错误被动（保持HAL的位宽） */
    uint32_t last_error_code; /* FDCAN最近一次错误码 */
} MotorManager_BusStatus;

/* 一次GROUP里的单个目标。应用层解析文本后填好再交给管理模块。 */
typedef struct
{
    uint8_t node_id;   /* 目标电机节点ID */
    float   angle_deg; /* 目标角度，单位：度，相对该电机的软件零点 */
} MotorManager_GroupTarget;

/* GROUP的结果：先整组检查，全部通过才发送。 */
typedef enum
{
    MOTOR_MGR_GROUP_SENT_ALL = 0, /* 整组检查通过且全部入队 */
    MOTOR_MGR_GROUP_REJECTED,     /* 整组检查未通过，一帧未发 */
    MOTOR_MGR_GROUP_PARTIAL,      /* 检查通过，但中途入队失败，只发出去一部分 */
} MotorManager_GroupOutcome;

/* ------------------------------------------------------------------
 * 生命周期
 * ------------------------------------------------------------------ */

/* 初始化：校验入参、启动两条CAN总线、绑定各节点所属总线并清零运行数据。
 * 用默认配置表："节点8在FDCAN1、节点1在FDCAN2"是配置表写死的映射，
 * 不是本接口的隐含规则——换一张表这两个节点可以落在别的总线上。
 * can1始终对应bus_index 0、can2对应bus_index 1，这个顺序不可交换。
 *
 * 就绪语义：只有两条总线都启动成功、节点表全部绑定完成，模块才进入就绪。
 * 任一环节失败（含入参为NULL、总线启动失败）都会保持未就绪，并清空节点表：
 * 此时控制接口一律返回MOTOR_MGR_REJECTED_NOT_INIT 且不发送任何CAN帧，
 * 查询接口按各自注释返回"未就绪"结果，不会把任何节点报成已配置。
 * 可以重复调用：失败后再次调用Init成功即可转为就绪。
 *
 * 返回HAL_OK表示已就绪；同步接口，不做任何等待。
 */
HAL_StatusTypeDef MotorManager_Init(FDCAN_HandleTypeDef *can1,
                                    FDCAN_HandleTypeDef *can2);

/* 用指定的配置表初始化，can1对应bus_index 0、can2对应bus_index 1。
 * 这是通用形式，MotorManager_Init等价于传默认配置表g_motor_config。
 * configs的内存在绑定期间必须保持有效（通常传静态表）。
 *
 * 在启动CAN和绑定电机之前先调用MotorConfig_Validate整表校验：
 * 数量、节点ID范围与唯一性、CAN通道、减速比、方向、角度限位、速度上限。
 * 任何一项不合法都直接失败、保持未就绪，此时不会start任何CAN总线，
 * 也不会用越界的bus_index去索引句柄数组。
 * 失败原因通过MotorManager_GetInitError读取。
 *
 * 返回HAL_OK表示已就绪并已按配置完成绑定。
 */
HAL_StatusTypeDef MotorManager_InitWithConfig(const MotorConfig *configs,
                                              uint8_t count,
                                              FDCAN_HandleTypeDef *can1,
                                              FDCAN_HandleTypeDef *can2);

/* 读取最近一次初始化失败的配置诊断，供应用层打印。
 * out_error：MotorConfig_Error，出参可为NULL。
 * out_index：出错配置项的下标，出参可为NULL。
 *
 * 返回1：上次初始化是被配置校验挡下的，两个出参已填好；
 *        此时模块保持未就绪，也没启动任何CAN总线。
 * 返回0：没有配置错误——要么上次初始化本来就成功（或还没调用过），
 *        要么失败在别处（总线句柄为NULL、CAN启动失败）。
 *        调用方应先看MotorManager_IsReady()再决定要不要报错，
 *        不能把"返回0"当成初始化成功。
 * 同步、只读，不改变任何状态。
 */
uint8_t MotorManager_GetInitError(MotorConfig_Error *out_error,
                                  uint8_t *out_index);

/* 主循环调度：接收CAN反馈、推进启停状态机、监测运行期异常。
 * 每次调用最多推进一步，不使用HAL_Delay，不阻塞。
 * 异步事件在这一步里通过回调送出。
 * 未就绪时直接返回，不接收也不发送任何CAN帧。同步接口。
 */
void MotorManager_Process(void);

/* 模块是否已就绪（Init成功且未被后续失败重置）。
 * 返回1表示控制接口可用。未就绪时所有控制接口都返回
 * MOTOR_MGR_REJECTED_NOT_INIT，查询接口见各自说明。同步、只读。
 */
uint8_t MotorManager_IsReady(void);

/* 注册事件回调；user原样回传给回调，可为NULL。
 * 传NULL取消订阅。同步接口，可在任意时刻调用。
 */
void MotorManager_SetEventCallback(MotorManager_EventCallback callback, void *user);

/* ------------------------------------------------------------------
 * 节点查询（只读）
 * ------------------------------------------------------------------ */

/* 配置表中的节点数量。未就绪时返回0，
 * 这样按GetNodeCount()遍历的调用方在未就绪时一台都不会碰。 */
uint8_t MotorManager_GetNodeCount(void);

/* 按下标取节点ID，index范围0..MotorManager_GetNodeCount()-1。
 * 越界或未就绪时返回MOTOR_MANAGER_INVALID_NODE，绝不返回节点号0。 */
uint8_t MotorManager_GetNodeId(uint8_t index);

/* 该节点号是否在配置表中。返回1表示已配置。
 * 未就绪时一律返回0：节点表尚未绑定，任何节点都不算已配置。
 * 注意节点0从未在配置表中，永远返回0。同步、只读。 */
uint8_t MotorManager_IsNodeConfigured(uint8_t node_id);

/* 是否有任一节点正在等待停止确认（不含已放弃的停止）。
 * BURST等诊断流量用它让路，避免占用发送队列干扰IDLE帧排空。
 * 未就绪时返回0（没有停止任务在推进）。 */
uint8_t MotorManager_AnyStopPending(void);

/* 取走"自上次调用以来是否收到过心跳"标记。返回1表示收到过并清除标记。
 * 用于板载活动指示，只统计心跳帧，不统计位置帧。 */
uint8_t MotorManager_TakeHeartbeatActivity(void);

/* 查询单个节点的状态副本。
 * 返回MOTOR_MGR_ACCEPTED表示查询成功；MOTOR_MGR_REJECTED_NODE表示节点未配置；
 * MOTOR_MGR_REJECTED_ARG表示out为NULL；MOTOR_MGR_REJECTED_NOT_INIT表示模块
 * 尚未就绪（此时不填out，节点表没有绑定，任何节点号都不算已配置）。
 * 只读，不改变任何状态。 */
MotorManager_Result MotorManager_GetStatus(uint8_t node_id,
                                           MotorManager_Status *out);

/* 查询单条总线的诊断副本，bus_index范围0..MOTOR_MANAGER_BUS_COUNT-1。
 * 返回MOTOR_MGR_ACCEPTED表示查询成功；越界或out为NULL返回MOTOR_MGR_REJECTED_ARG。
 * 只读寄存器，不发送CAN帧，不改变电机状态。
 * started=0表示这条总线还没被本模块接管（未就绪，或Init没走到这条总线）；
 * started=1但valid=0表示外设已接管但状态寄存器读取失败。
 * 未就绪时返回ACCEPTED并把started/valid都置0，应用层据此提示未启动。 */
MotorManager_Result MotorManager_GetBusStatus(uint8_t bus_index,
                                              MotorManager_BusStatus *out);

/* ------------------------------------------------------------------
 * 控制接口
 *
 * 全部同步返回"是否受理"，返回已受理不代表电机已经开始动作。
 * 后续进度通过事件回调上报。
 *
 * 统一前置条件：模块必须已就绪（MotorManager_IsReady()为1）。
 * 未就绪时下面每个接口都返回MOTOR_MGR_REJECTED_NOT_INIT 且不发送任何CAN帧。
 * 在线检查在本层统一执行：除RequestStop/RequestStopAll 按注释允许对离线节点
 * 请求停止外，其余接口都要求该节点心跳在线，否则返回
 * MOTOR_MGR_REJECTED_OFFLINE。应用层不要重复实现这些检查，
 * 否则串口路径上的前置拦截会掩盖本层的真实返回码。
 * ------------------------------------------------------------------ */

/* 位置模式启动：先保持当前位置，再请求进入闭环。
 * 受理条件（任一不满足即拒绝，返回对应原因）：无未确认的停止、无启动流程在推进、
 * 未在运行、有近期IDLE心跳且无轴错误、位置反馈新鲜、电机已停稳。
 * 受理后异步推进，进度见POSITION_READY / POSITION_START_* 事件。
 */
MotorManager_Result MotorManager_StartPosition(uint8_t node_id);

/* 速度模式启动或运行中调速。
 * velocity_rev_s：目标速度，单位仍是电机轴转/秒（本次不改变单位），
 * 但**正负号按配置后的关节正方向解释**：正数表示关节正方向运动。
 * 下发前本模块会乘上配置方向，驱动器收到的始终是电机轴方向的值。
 * 方向为+1（默认配置）时与拆分前完全一致。
 *
 * 受理条件：模块已就绪、节点已配置、速度是有限数、
 * 绝对值不超过该电机配置的max_velocity_rev_s、停止已确认、
 * 位置模式未占用、没有启动流程在推进、心跳在线、驱动器无锁存错误。
 * 超过上限返回MOTOR_MGR_REJECTED_SPEED_LIMIT，不静默截断，
 * 也不会下发任何速度帧。
 * 失联时既不能启动也不能调速：驱动器状态未知，返回MOTOR_MGR_REJECTED_OFFLINE。
 * 位置模式占用中会被拒绝（需先请求停止）。
 * 已经在该模式下运行时只更新速度并同步返回MOTOR_MGR_ACCEPTED_UPDATED；
 * 否则登记启动流程，异步进度见SPEED_READY / SPEED_START_* 事件。
 *
 * SPEED_READY事件里的velocity_rev_s同样是这个关节方向的数，
 * 不会因为配置方向为-1就回报成相反数；驱动器实际收到的值在
 * velocity_driver_rev_s里，详见MotorManager_EventInfo的说明。
 */
MotorManager_Result MotorManager_StartVelocity(uint8_t node_id,
                                               float velocity_rev_s);

/* 设置软件零点：把当前关节位置记为零点基准，不触发驱动器校准，不发CAN。
 * 受理条件：模块已就绪、节点已配置、停止已确认、心跳在线、未在运行、
 * 驱动器处于IDLE、位置反馈新鲜且电机已停稳。
 * 失联时拒绝（MOTOR_MGR_REJECTED_OFFLINE）：零点只能建立在可信的当前位置上，
 * 心跳断了就不知道这个位置是不是最后一刻的残留值。
 * 受理即完成，返回MOTOR_MGR_ACCEPTED。
 */
MotorManager_Result MotorManager_SetZero(uint8_t node_id);

/* 发送单台电机的绝对位置目标。
 * angle_deg：相对软件零点的目标角度，单位度。上下限取该电机配置表里的
 * min_angle_deg/max_angle_deg（默认配置是±30°），超出即拒绝。
 *
 * 换算按配置方向进行，方向同时作用于目标与反馈：
 *   电机轴位置目标 = 软件零点转数 + 方向 × 输出轴目标角度 × 减速比 ÷ 360
 * 所以方向为-1时，正的角度目标对应电机轴向负方向走。
 *
 * 受理条件：已按P进入位置保持、控制确已闭环、反馈新鲜、已设零点、
 * 减速比有效、目标在限位内、换算后的目标为有限数。全部通过才会实际发送。
 * 返回MOTOR_MGR_ACCEPTED_SENT表示目标帧已入队，不代表电机已到位；
 * 返回TX_BUSY表示队列满、本帧没发出去，需要重发。
 */
MotorManager_Result MotorManager_SetPosition(uint8_t node_id, float angle_deg);

/* 一次下发多台电机的目标，用于GROUP。
 * targets/count：目标数组及其个数，count不能超过配置的节点数。
 *
 * 发送任何帧之前，先做两步检查：
 *   1) 整组内不得有重复节点。同一节点出现两次时目标含义不明确，
 *      而且会让一条指令对同一台电机发两帧，因此整组拒绝，
 *      fail_reason=MOTOR_MGR_REJECTED_DUPLICATE、fail_index=重复出现的那个下标、
 *      sent_count=0，一帧都不发。应用层不要依赖自己的去重，
 *      本层的检查才是最终保证。
 *   2) 对整组做与MotorManager_SetPosition完全相同的检查，
 *      任意一台不通过就一台都不发。
 *
 * 返回MOTOR_MGR_GROUP_REJECTED时，fail_reason/fail_index给出第一台不通过的
 * 原因和下标，sent_count必定为0；
 * 返回MOTOR_MGR_GROUP_PARTIAL时，它们给出入队失败的那一台及
 * 原因，sent_count给出实际入队的帧数，之前已入队的帧无法撤回。
 * 三个出参都可以传NULL。CAN发送不是原子操作。
 */
MotorManager_GroupOutcome MotorManager_SetGroupPositions(
    const MotorManager_GroupTarget *targets,
    uint8_t count,
    MotorManager_Result *fail_reason,
    uint8_t *fail_index,
    uint8_t *sent_count);

/* 请求退出闭环并停止。
 * 会把该节点尚未完成的启动步骤一并取消，避免停止之后又被重新开起来。
 * 停止流程已在处理中时返回MOTOR_MGR_ACCEPTED_ALREADY，不重复登记，
 * 也不会因此延长超时时间。
 * 受理只表示IDLE帧准备发送，真正停止的确认见IDLE_CONFIRMED事件。
 *
 * 与其他控制接口不同，本接口刻意不做在线检查：
 * 节点只要已配置就允许尝试发送，失联时也要能试着让它停下来。
 * 但模块未就绪（MOTOR_MGR_REJECTED_NOT_INIT）时仍然拒绝——
 * 那时没有可用的总线句柄，发送会踩空指针。
 */
MotorManager_Result MotorManager_RequestStop(uint8_t node_id);

/* 对配置表中每一台电机请求停止，返回本次新登记的台数。
 * 等价于逐台调用MotorManager_RequestStop；需要逐台结果时应用层自行遍历
 * GetNodeCount/GetNodeId（未就绪时GetNodeCount为0）。
 * 与RequestStop一致：不做在线检查，但未就绪时一台都不登记，返回0。
 * 同步接口，异步结果同样只看事件。
 */
uint8_t MotorManager_RequestStopAll(void);

/* ------------------------------------------------------------------
 * 诊断接口
 * ------------------------------------------------------------------ */

/* 发送一帧"清错误"，用于诊断发送队列压力。
 * 刻意不做任何状态检查：不看在线、不看反馈、不看轴状态，只压CAN发送这一层。
 * 副作用：会清掉驱动器上锁存的错误，也会往总线上发帧。要排查错误请先看状态。
 * 返回HAL_BUSY表示队列满、本帧未发出，可稍后重发；
 * 节点未配置或模块未就绪时返回HAL_ERROR（未就绪时也一帧不发）。同步接口。
 */
HAL_StatusTypeDef MotorManager_DiagClearErrors(uint8_t node_id);

#endif
