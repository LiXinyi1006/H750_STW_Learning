#ifndef MOTOR_MANAGER_H
#define MOTOR_MANAGER_H

#include "stm32h7xx_hal.h"
#include "motor_config.h"
#include "bsp_can.h" /* 非电机设备的分流回调按板级帧类型交付 */
#include "stw_motor.h" /* 驱动器原始力矩反馈的值类型 */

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
 *
 * 运行期有两道自动保护，触发后都走完整的停止流程，并且都要人工重新启动：
 *   - 速度模式越限：输出轴角度越过该电机的配置限位，而且当前速度命令
 *     还在把它往限位外推（已经越限、正在往回走的不会被打断）；
 *   - 主机链路超时：上位机超过设定时间没有发来任何命令。
 * 两道保护都只上报事件、只登记停止，不做任何自动恢复——保护停机之后
 * 必须由操作者确认现场再启动。
 *
 * 除这两道自动保护外还有一道**人工急停**（RequestEmergencyStop）：
 * 触发源是操作者，不是某个条件，所以它不挑对象、对全部已配置节点生效，
 * 而且要显式解除才能重新启动。三者走的是同一条停止路径。
 *
 * 位置模式另有到位跟踪：显式下发的目标会被跟到"在容差内且停稳"为止，
 * 超时未到和被外力推走都通过事件上报。这三个事件**只报不做**，
 * 与上面两道保护的"报完就停"正好相反，原因见MotorManager_Status里
 * position_arrived那段。容差、稳多久、超时多久都是本模块的固定参数，
 * 不对外开放配置——现场要改就改motor_manager.c顶部的具名常量。
 *
 * ------------------------------------------------------------------
 * 力矩：两条路，都在本模块里做门控，都不允许绕过
 *
 * 设备层已经把帧的编码做好了（Motor_SetPositionWithTorqueFeedForward /
 * Motor_SetTorqueMode / Motor_SetTorque / Motor_SetLimits），但**帧怎么发、
 * 什么时候能发、什么时候必须收手**全在这里。理由和前几轮一样：
 * 一条绕开状态检查的发送路径等于没有保护，BURST就是那个反面教材。
 *
 *   **力矩前馈探针**（ProbeTorqueFeedForward）
 *     位置模式保持中，在0x0C的后两字节里带一个力矩。驱动器自己的位置环
 *     仍然是主机，前馈只是叠加在上面——最坏结果是位置被顶偏，不会持续出力。
 *     用途是**量出符号、量级、以及力矩算电机轴还是输出轴**这三个未知。
 *
 *   **纯力矩模式探针**（StartTorqueMode）
 *     切到control_mode=1，驱动器不再管位置。这一条没有任何一层会自动收手：
 *     参数错了、链路断了、STM32挂了，结果都是"一直推"。
 *     所以它的进入序列**自带限流**（先0x0F压住电流上限再进模式），
 *     退出**自带归零**（先0x0E给0再登记停止），并且在本模块里多挂了一道
 *     **转速越限**判定（驱动器侧那道vel_limit在力矩模式下不一定生效）。
 *
 * 两者共用"当前生效的力矩"这一个状态，因为它们不可能同时存在：
 * 前馈要求位置模式保持中，力矩模式要求已经切出位置模式。
 *
 * 力矩生效期间，四个控制入口（StartPosition/StartVelocity/SetPosition/
 * SetZero）一律拒绝，必须先撤下力矩。停止、急停、掉线、驱动器报错、
 * 反馈过期、角度越限、转速越限——任何一条都会立刻撤下力矩，
 * 并把原因通过*_ENDED事件报出去。
 *
 * **力矩撤下和"停下来"是两件事**：撤下只是发一帧把力矩置0，
 * 电机仍可能被负载推动；要真正停住得走停止流程。本模块在撤下之后
 * 一律登记停止，除非停止流程本来就已经在跑。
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
    MOTOR_MGR_REJECTED_GROUP_BUSY,    /* 上一组GROUP目标还在发送中，先等它结束 */
    /* 急停已锁存，除了"继续停"之外一切控制请求都被拒绝。
     * 追加在末尾而不是插进上面某一组：下面几个拒绝原因是按"检查顺序"排的，
     * 但这一条不属于那个顺序——它先于所有其它检查成立，谁来了都挡。
     * 放末尾也顺带避免改动已有取值的数值。
     */
    MOTOR_MGR_REJECTED_ESTOP,         /* 急停锁存中，必须先解除才能重新启动 */

    /* 力矩探针。同样追加在末尾：它们和上面那批不是一个检查顺序上的东西，
     * 而且这样不动已有取值的数值。
     */
    MOTOR_MGR_REJECTED_PROBE_RANGE,   /* 力矩/持续时长/电流上限超出探针允许范围 */
    MOTOR_MGR_REJECTED_NO_HOLD,       /* 没有可用的位置保持点（没按过P，或P的保持帧没发出去） */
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

/* 力矩被撤下的原因，随TORQUE_FF_ENDED / TORQUE_MODE_ENDED给出。
 * 前馈和力矩模式共用这一套：两者的触发条件几乎一一对应，
 * 分开两套只会让应用层多写一个switch。
 */
typedef enum
{
    MOTOR_MGR_TORQUE_END_EXPIRED = 0,   /* 到了申请时给的时长，自动收手 */
    MOTOR_MGR_TORQUE_END_REQUESTED,     /* 操作者显式撤下 */
    MOTOR_MGR_TORQUE_END_STOPPED,       /* 停止流程已经在跑（含急停、X、STOP ALL） */
    MOTOR_MGR_TORQUE_END_ANGLE_LIMIT,   /* 越过该电机配置的角度限位 */
    MOTOR_MGR_TORQUE_END_VEL_LIMIT,     /* 转速越过该电机配置的速度上限 */
    MOTOR_MGR_TORQUE_END_FEEDBACK_LOST, /* 位置反馈不新鲜 */
    MOTOR_MGR_TORQUE_END_OFFLINE,       /* 心跳超时，节点失联 */
    MOTOR_MGR_TORQUE_END_AXIS_ERROR,    /* 驱动器上报错误 */
    MOTOR_MGR_TORQUE_END_LEFT_CLOSED_LOOP, /* 驱动器自己退出了闭环 */
    MOTOR_MGR_TORQUE_END_ABORTED,       /* 进入序列中途失败，力矩从来没生效过 */
} MotorManager_TorqueEndReason;

/* 力矩当前处在哪个阶段。
 *
 * 只有三种**持续**状态，没有"正在撤下"这一档：撤下是同步做完的
 * ——发一帧置0、上报、登记停止，一轮里走完。撤不掉那一帧不重试，
 * 因为紧接着的停止流程发的是IDLE，它本身就让电机断力；
 * 真发不出去时停止流程会如实报STOP_UNCONFIRMED，那是已有的、更准的信号。
 * 再自造一个"正在撤"的状态只会多一个和停止流程打架的东西。
 */
typedef enum
{
    MOTOR_MGR_TORQUE_NONE = 0,      /* 没有力矩在下发 */
    MOTOR_MGR_TORQUE_FF_ACTIVE,     /* 前馈生效中，位置环仍是主机 */
    MOTOR_MGR_TORQUE_MODE_ARMING,   /* 力矩模式进入序列推进中，**力矩还没出力** */
    MOTOR_MGR_TORQUE_MODE_ACTIVE,   /* 力矩模式生效中，位置环已经不在 */
} MotorManager_TorquePhase;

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

    /* 运行期保护：两者都已自动登记停止流程，事件只说明"为什么"。
     * 看到这两个事件之后，紧接着还会收到STOP_SCHEDULED/STOP_ALREADY_PENDING，
     * 停止是否真的完成仍然只看IDLE_CONFIRMED。
     */
    MOTOR_MGR_EVENT_SPEED_LIMIT_TRIPPED,    /* 速度模式越限，已自动请求停止 */
    MOTOR_MGR_EVENT_HOST_LOST,              /* 主机链路超时，已自动请求停止 */

    /* 到位跟踪。只对应用层显式下发的目标有效，见MotorManager_SetPosition。
     *
     * 三个事件都**不改变任何控制状态**：位置模式下驱动器本来就在顶着目标
     * 主动纠偏，软件在这里停机只会把关节变软，正好放掉一个还在工作的闭环。
     * 报给上位机、由它决定怎么办，是这一层唯一该做的事。
     *
     * 一次目标最多报一条REACHED；报过之后若被外力推出容差带，再报一条
     * DEPARTED，回到容差带内则重新报REACHED（两者阈值不同，不会来回抖）。
     * NOT_REACHED在同一个目标上只报一次，且**不中止跟踪**——
     * 超时说明"还没到"，不代表"不会到了"，之后真到了仍然报REACHED。
     */
    MOTOR_MGR_EVENT_POSITION_REACHED,       /* 目标已到达并停稳 */
    MOTOR_MGR_EVENT_POSITION_NOT_REACHED,   /* 超时仍未到达，驱动器仍在尝试 */
    MOTOR_MGR_EVENT_POSITION_DEPARTED,      /* 到位后又被外力推出容差带 */

    /* ---- 整组目标的发送进度 ----
     * 只回答"帧有没有发出去"，不回答电机有没有到位——到位由上面三个
     * POSITION_*事件逐台报。两者分开是因为它们的时间尺度差得很远：
     * 整组的帧十几毫秒就发完了，到位要几秒。
     */
    MOTOR_MGR_EVENT_GROUP_SENT,             /* 整组目标已全部入队 */
    MOTOR_MGR_EVENT_GROUP_INCOMPLETE,       /* 有目标没能入队，到此为止，剩余不再尝试 */

    /* 节点健康。这一组与运行状态无关：**空闲的电机掉线照样报**。
     *
     * 之前只有MonitorRunning在盯着心跳和错误，而它只在run_requested非0时跑，
     * 所以一台停着的电机拔了线、或者锁存了一个错误码，串口上一点动静都没有。
     * 对上位机来说"这台电机还在不在"和"它转得对不对"是两件事，必须都能收到。
     *
     * NODE_OFFLINE / NODE_ONLINE 是**边沿**事件，只在状态翻转的那一轮报一次，
     * 不会每轮刷屏。ONLINE同时覆盖"首次上线"和"掉线后回来"两种情况，
     * 靠zero_valid区分：为0表示这个节点的零点已经作废，用之前必须先按Z。
     *
     * AXIS_ERROR 在错误码**新出现或发生变化**时报，带着新的错误码；
     * 同一个码持续上报不会反复触发。它只上报，**不清除驱动器错误、不改任何状态**
     * （要清错误走MotorManager_DiagClearErrors）。
     *
     * FEEDBACK_LOST 是心跳正常、位置帧却断了（驱动器还在说话，只是不再报位置）。
     * 这种情况下越限保护会失明——SpeedRunTripsLimit拿不到新鲜反馈就直接不判。
     * 所以**速度模式**下它会登记停止流程（和另两道保护一样），
     * **位置模式**下只上报：那时驱动器自己闭环顶着目标，限位保护本来就不参与。
     */
    MOTOR_MGR_EVENT_NODE_OFFLINE,           /* 心跳超时，节点失联；零点已作废 */
    MOTOR_MGR_EVENT_NODE_ONLINE,            /* 收到心跳（首次上线或掉线后回来） */
    MOTOR_MGR_EVENT_AXIS_ERROR,             /* 驱动器上报了新的错误码 */
    MOTOR_MGR_EVENT_FEEDBACK_LOST,          /* 位置反馈超时；速度模式下已登记停止 */

    /* 急停。锁存那一刻对每台"还有运行请求"的电机各送一条，之后不再重复送——
     * 去抖沿用stop_step，和另两道保护同一个路子。
     *
     * 看到它之后紧接着还会收到STOP_SCHEDULED/STOP_ALREADY_PENDING，
     * 停止是否真的完成仍然只看IDLE_CONFIRMED。
     * **急停的解除不发事件**：解除是操作者的动作，他自己知道，
     * 这里再送一条只是把"我刚刚按的按钮"回声一遍。
     * 上位机要确认解除成功，查MotorManager_IsEmergencyStopped即可。
     */
    MOTOR_MGR_EVENT_EMERGENCY_STOP,

    /* 力矩。APPLIED在那一帧真的入队之后才报（和SPEED_READY同一条规矩：
     * 请求被受理不等于帧发出去了），ENDED报的是"力矩已经不再下发了"，
     * 原因见torque_end_reason。
     *
     * ENDED之后**通常还会跟着一条STOP_SCHEDULED**：撤下力矩和停住电机
     * 是两件事，本模块撤下之后一律登记停止。已经停在停止流程里的
     * （原因STOPPED）不会再登记一次，那时看到的是STOP_ALREADY_PENDING。
     */
    MOTOR_MGR_EVENT_TORQUE_FF_APPLIED,      /* 力矩前馈已下发 */
    MOTOR_MGR_EVENT_TORQUE_FF_ENDED,        /* 力矩前馈已撤下 */
    MOTOR_MGR_EVENT_TORQUE_MODE_APPLIED,    /* 已进入力矩模式并给出第一个力矩 */
    MOTOR_MGR_EVENT_TORQUE_MODE_ENDED,      /* 力矩模式已退出 */
} MotorManager_Event;

/* 事件负载。未使用到的字段一律为0。 */
typedef struct
{
    uint8_t node_id;         /* 事件相关节点ID */
    uint8_t abort_reason;    /* MotorManager_AbortReason，启动取消事件使用 */
    uint8_t release_reason;  /* MotorManager_ReleaseReason，运行释放事件使用 */
    uint8_t last_axis_state; /* 最后已知的驱动器状态，RUN_RELEASED使用 */

    /* NODE_OFFLINE / NODE_ONLINE使用：**事件发生之后**该节点的零点是否仍然有效。
     * 掉线会把零点作废，所以OFFLINE事件里它是0；ONLINE事件里它为0表示
     * "这个节点回来了，但零点已经没了，用之前必须先按Z"。其它事件保持0。
     */
    uint8_t zero_valid;

    /* AXIS_ERROR使用：驱动器心跳里上报的错误码，就是一个uint32。
     * 它是个位掩码/枚举混合体，含义查驱动器手册，管理层不解释它，
     * 只负责把变化传出去。
     */
    uint32_t axis_error;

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

    /* 事件发生那一刻的关节角度，单位：度，相对软件零点。是当时的快照，
     * 不是当前值。SPEED_LIMIT_TRIPPED用它说明越了多少；HOST_LOST用它记录
     * 失联时的姿态；三个到位事件用它说明"报的时候人到底在哪儿"。
     */
    float   angle_deg;

    /* 只有到位事件用它：这次下发的目标角度，单位：度，关节方向。
     * 和angle_deg一起看才知道偏了多少、往哪边偏。其它事件恒为0。
     */
    float   target_angle_deg;

    /* GROUP_SENT / GROUP_INCOMPLETE使用：本组目标总数与已成功入队的帧数。
     * INCOMPLETE时group_sent < group_total，差额就是没发出去的台数；
     * 卡在哪一台看node_id，为什么卡住看reject_reason。其它事件恒为0。
     *
     * 注意INCOMPLETE**不代表已经发出去的那几台会停下来**——它们照常执行
     * 自己的目标。要不要整组收场由主机决定（STOP ALL或逐台重发），
     * 管理层只负责把"发到哪儿了"说清楚。
     */
    uint8_t group_sent;
    uint8_t group_total;

    /* GROUP_INCOMPLETE使用：卡住那一台的拒绝原因，取值同MotorManager_Result。
     * 用uint8_t而不是枚举类型，是为了不把控制接口的返回码类型拖进事件负载里。
     */
    uint8_t reject_reason;

    /* 四个力矩事件使用。
     *
     * torque_nm是两个方向都**没有**换算过的原样值——和STOP ALL那批一样，
     * 这里给的是"我们申请的那个数"，不是"驱动器实际出了多大的力"。
     * 那两件事差一个torque_constant和一个减速比，都还没标定过。
     *
     * ENDED事件里torque_nm是**被撤下的那个值**，torque_elapsed_ms是它
     * 实际生效了多久。这两个数放在一起才说明白"撤的时候身上还带着多大力"。
     * APPLIED事件里torque_elapsed_ms恒为0。
     */
    float    torque_nm;
    uint16_t torque_elapsed_ms;
    /* MotorManager_TorqueEndReason，只有两个ENDED事件用它。 */
    uint8_t  torque_end_reason;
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
    float    output_velocity_deg_s; /* 输出轴度/秒，含减速比与配置方向 */
    uint32_t feedback_tick; /* 最近编码器帧的接收时刻，观察器只处理新样本 */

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

    /* ---- 到位跟踪 ----
     *
     * 只跟踪应用层显式下发的目标（SetPosition / SetGroupPositions）。
     * 按P进入位置保持时驱动器也会收到一帧目标，但那是"就待在这儿"、
     * 不是"去那儿"，所以不跟踪——跟了的话每次P都会立刻报一次到位。
     *
     * 上位机问的四件事靠这几个字段回答：
     *   已发送   SetPosition返回ACCEPTED_SENT，或GROUP的sent_count
     *   执行中   position_commanded为1、position_arrived为0
     *   已到位   position_arrived为1
     *   失败     收到NOT_REACHED事件，此时position_arrived仍为0
     *
     * position_arrived只说明"软件判定它到位了"。**判定依据是反馈角度和
     * 驱动器报的转速，不是驱动器自己声明的"到位"标志**——这套协议的
     * 心跳里没有那个东西。所以它受反馈新鲜度和编码器可信度约束，
     * 反馈一陈旧就停止判定（见motor_manager.c的MonitorArrival）。
     */
    uint8_t  position_commanded;  /* 1=有未完成的目标正在跟踪 */
    uint8_t  position_arrived;    /* 1=已到位（在容差内且停稳） */
    float    position_target_deg; /* 最近一次成功下发的目标，度，关节方向 */
    float    position_error_deg;  /* 当前角度与目标的差，度。无目标时为0 */

    /* ---- 力矩 ----
     * torque_nm是**我们申请的那个数**，不是驱动器实际出了多大的力——
     * 两者差一个torque_constant和一个减速比，都还没标定。
     * 想知道"到底出没出力、出了多少"要看电源电流或者0x014 Get_Iq。
     */
    uint8_t  torque_phase;        /* MotorManager_TorquePhase */
    float    torque_nm;           /* 当前下发的力矩，N·m，关节方向。没有时为0 */
    uint32_t torque_remaining_ms; /* 距到期还有多久。没有力矩时为0 */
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

/* GROUP的结果：先整组检查，全部通过才**开始**发送。
 *
 * 返回SENDING只说明受理了，不代表已经发出去：帧是分批发的，由
 * MotorManager_Process按节拍推进，完成或失败再送事件
 * （GROUP_SENT / GROUP_INCOMPLETE）。要查中间进度用GroupSendProgress。
 *
 * 为什么要分批：发送FIFO只有3格（main.c的TxFifoQueueElmtsNbr），
 * 1Mbps下排空一帧约110微秒，而连着发下一个目标只要几微秒。
 * 所以"一口气发完整组"这件事对超过3个目标根本不成立——
 * 第4帧必定撞上队列满。分批之后八台最多十几毫秒发完。
 */
typedef enum
{
    MOTOR_MGR_GROUP_REJECTED = 0, /* 整组检查未通过，一帧未发 */
    MOTOR_MGR_GROUP_SENDING,      /* 整组检查通过，帧正在按节拍发出 */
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

/* 非电机设备的收帧回调。
 * 参数是**收到这一帧的那条总线**（0=FDCAN1，1=FDCAN2）和整帧内容；
 * user是登记时原样存下的指针。回调在主循环里同步执行，
 * 实现里只做解析和记录，不要在里面printf或长时间等待。
 */
typedef void (*MotorManager_FrameCallback)(uint8_t bus_index,
                                           const BSP_CAN_Frame *frame,
                                           void *user);

/* 只读旁路观察：在设备分流之前交付已接收的Classic标准数据帧。
 * 不额外读取FIFO、不吞帧。回调只能复制/计数，不能打印或等待。
 * 传NULL关闭；重新初始化管理器后需重新登记。 */
void MotorManager_SetRxObserver(MotorManager_FrameCallback callback, void *user);

/* 把"某条总线上的某个完整标准帧ID"登记成非电机设备的报文。
 *
 * 为什么要专门登记而不是让设备自己匹配ID：一个硬件RX FIFO只能有一个读取
 * 入口。两条总线的FIFO都由ReceiveMotorFrames独占读取，设备驱动若自己去
 * 调BSP_CAN_Receive，两边就会互相抢帧——每帧只被其中一方拿到，
 * 表现为电机和IMU都时好时坏。所以由管理层统一读、按总线+ID分流出来。
 *
 * **总线和ID必须同时匹配**才算命中：只看ID的话，两条总线上各挂一台
 * 同ID设备时会把两台的帧混成一路。
 *
 * 命中之后这一帧不再进电机解析器，也不计入"未知节点"丢帧统计——
 * 它本来就不是电机报文，算进丢帧会让CAN诊断显示出一堆不存在的掉线。
 *
 * frame_id是完整的11位标准帧ID，不是节点号；高位超过0x7FF的值不会被登记。
 * bus_index越界、frame_id超范围或callback为NULL时返回HAL_ERROR。
 * 同一个(总线,ID)重复登记会用新的回调覆盖旧的。
 * 槽位有限（见实现），满了返回HAL_ERROR。
 * 同步接口，请在MotorManager_Init成功之后调用。
 */
HAL_StatusTypeDef MotorManager_RegisterAuxFrame(uint8_t bus_index,
                                                uint32_t frame_id,
                                                MotorManager_FrameCallback callback,
                                                void *user);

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
/* 采样与角度、心跳各自计时。valid仅表示收到过有效样本。 */
MotorManager_Result MotorManager_GetDriveTorque(uint8_t node_id,
                                                STW_TorqueFeedback *out);
/* 只读请求；未在线、启停/急停推进、队列非空时跳过本次查询。 */
HAL_StatusTypeDef MotorManager_RequestDriveTorque(uint8_t node_id);

/* 查询单个节点的**固定配置**副本（节点ID、总线、减速比、方向、角度限位、
 * 速度上限）。out按值拷出，调用方改它不影响管理模块。
 *
 * 为什么要有这个接口：角度限位是"上层自己也要用的数"，不只是管理层的
 * 内部判据。上层若自己再抄一份限位常量，改配置表时两处就会不一致——
 * 而这类不一致的表现是"上层以为在限位内、管理层判定超限"，最难查。
 * 拿这里的副本去做限幅，交集就是真的交集。
 *
 * 返回MOTOR_MGR_ACCEPTED表示查询成功；MOTOR_MGR_REJECTED_NODE表示节点
 * 未配置；MOTOR_MGR_REJECTED_ARG表示out为NULL；MOTOR_MGR_REJECTED_NOT_INIT
 * 表示模块尚未就绪（此时不填out）。只读，不发送CAN帧。
 */
MotorManager_Result MotorManager_GetNodeConfig(uint8_t node_id,
                                               MotorConfig *out);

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
/* output_deg_s 为减速后输出轴角速度上限，0 沿用默认轨迹。 */
MotorManager_Result MotorManager_StartPositionAtSpeed(uint8_t node_id, float output_deg_s);
/* 提供给 NODES 的轨迹速度上限，单位为输出轴 °/s。cfg 来自已校验的节点配置。 */
float MotorManager_GetPositionSpeedLimitDegS(const MotorConfig *cfg);

/* 速度模式启动或运行中调速。
 * velocity_rev_s：目标速度，单位仍是电机轴转/秒（本次不改变单位），
 * 但**正负号按配置后的关节正方向解释**：正数表示关节正方向运动。
 * 下发前本模块会乘上配置方向，驱动器收到的始终是电机轴方向的值。
 * 方向为+1（默认配置）时与拆分前完全一致。
 *
 * 受理条件：模块已就绪、节点已配置、速度是有限数、
 * 绝对值不超过该电机配置的max_velocity_rev_s、停止已确认、
 * 位置模式未占用、没有启动流程在推进、心跳在线、驱动器无锁存错误、
 * **已设置软件零点**。
 * 超过上限返回MOTOR_MGR_REJECTED_SPEED_LIMIT，不静默截断，
 * 也不会下发任何速度帧。
 *
 * 为什么速度模式也要零点：速度命令没有任何内在边界，驱动器会一直按最后
 * 一条速度转下去直到收到新命令。软件这边唯一的刹车判据就是"输出轴角度
 * 越过配置限位"，而角度是相对软件零点算的——没有零点就没有可信角度，
 * 限位保护形同虚设。未设零点返回MOTOR_MGR_REJECTED_NO_ZERO。
 * 位置模式本来就有这个前提，这里只是拉齐。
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
 * min_angle_deg/max_angle_deg（默认配置是±45°），超出即拒绝。
 *
 * 换算按配置方向进行，方向同时作用于目标与反馈：
 *   电机轴位置目标 = 软件零点转数 + 方向 × 输出轴目标角度 × 减速比 ÷ 360
 * 所以方向为-1时，正的角度目标对应电机轴向负方向走。
 *
 * 受理条件：已按P进入位置保持、控制确已闭环、反馈新鲜、已设零点、
 * 减速比有效、目标在限位内、换算后的目标为有限数。全部通过才会实际发送。
 * 返回MOTOR_MGR_ACCEPTED_SENT表示目标帧已入队，不代表电机已到位；
 * 返回TX_BUSY表示队列满、本帧没发出去，需要重发。
 *
 * **只有返回ACCEPTED_SENT时才登记到位跟踪**：帧没发出去就没有目标可言，
 * 跟着等一个驱动器根本不知道的目标，三秒后必定报一条假超时。
 *
 * 登记之后本模块会一直跟到出结果为止：
 *   到位    → POSITION_REACHED
 *   超时未到 → POSITION_NOT_REACHED（驱动器仍在尝试，跟踪不中止）
 *   到位后又偏出去 → POSITION_DEPARTED
 * 停止流程一登记、或位置模式本身结束，跟踪立即作废——那之后电机是被
 * 命令停下的，再报"没到位"没有意义。
 *
 * 新目标顶掉旧目标：旧目标若还没到，不会补报一条NOT_REACHED。
 * 操作者已经改主意了，再报上一个目标没到只是噪声。
 */
MotorManager_Result MotorManager_SetPosition(uint8_t node_id, float angle_deg);

/* ------------------------------------------------------------------
 * 力矩
 *
 * 探针的允许范围放在头文件里，因为它是**接口契约的一部分**：
 * 调用方必须知道合法区间才能传对参数。真正可调的是motor_manager.c
 * 顶部那几个以TORQUE_开头的常量，这里只是把它们摊开给应用层看。
 * ------------------------------------------------------------------ */

/* 探针允许的最大力矩，N·m。**这个数不是"安全力矩"**，
 * 是一个"小到推不动关节、又能看出有没有出力"的量级上界：
 * 电机铭牌额定5N·m、峰值11N·m（见交付说明25.2），2N·m在上界之内。
 */
#define MOTOR_MANAGER_TORQUE_MAX_NM   2.0f
/* 探针允许的持续时长，毫秒。上限压着"人来得及反应"这条线，
 * 不是压着驱动器或电机的极限。
 */
#define MOTOR_MANAGER_TORQUE_MIN_MS   50U
#define MOTOR_MANAGER_TORQUE_MAX_MS   10000U
/* 进力矩模式时要压下去的电流上限，安培。
 * 下限不能是0：0等于把电机限死，看上去和"没接线"一模一样。
 */
#define MOTOR_MANAGER_TORQUE_MIN_A    0.5f
#define MOTOR_MANAGER_TORQUE_MAX_A    5.0f

/* 力矩前馈探针：在位置保持中叠加一个力矩，持续duration_ms后自动归零。
 *
 * **这是两条力矩路线里安全的一条**：驱动器自己的位置环仍然是主机，
 * 前馈只是叠在它的输出之上。最坏结果是位置被顶偏，不会持续出力。
 * 用途是把三个还没验证过的未知量出来——力矩的符号、量级，
 * 以及它算电机轴还是输出轴（见交付说明25.3）。
 *
 * 受理条件比SetPosition更严，除了它那一整套之外还要：
 *   - 该电机当前没有力矩在下发（前馈和力矩模式互斥）；
 *   - **没有正在跟踪的位置目标**。正在往某个角度走的时候加前馈，
 *     量到的是"位置环输出+前馈"的合成结果，分不出前馈自己的大小；
 *     而且这时转速本来就高，转速越限判定会误报。
 *
 * torque_nm为负表示反方向，**第一次给之前不要假定哪个方向是"抬"**。
 * duration_ms到点自动撤下，不需要调用方盯着；提前撤下用ClearTorque。
 *
 * 返回ACCEPTED_SENT表示那一帧真的入队了，之后会收到TORQUE_FF_APPLIED。
 * 撤下时收到TORQUE_FF_ENDED，原因见torque_end_reason。
 */
MotorManager_Result MotorManager_ProbeTorqueFeedForward(
    uint8_t node_id,
    float torque_nm,
    uint32_t duration_ms);

/* 撤下当前生效的力矩前馈或力矩模式，并登记一次停止。
 *
 * 已经不在生效中的返回REJECTED_ARG。返回到ACCEPTED就表示力矩**已经**
 * 从本模块的状态里撤掉了——但"撤掉"和"电机不再出力"之间还有一层：
 * 撤下那一帧是尽力而为的，发不出去不重试也不报错（理由见TorquePhase的注释）。
 * 紧接着的停止流程会发IDLE，它才是真正让电机断力的那一步；
 * 那一步的结果由STOP_CONFIRMED/STOP_UNCONFIRMED如实报告。
 *
 * 正常路径不需要调它：到期会自动撤，停止/急停/掉线也会撤。
 */
MotorManager_Result MotorManager_ClearTorque(uint8_t node_id);

/* 纯力矩模式探针：切到control_mode=1，直接给力矩，持续duration_ms。
 *
 * **这是危险的那一条**。驱动器不再管位置，没有任何一层会自动收手：
 * 参数错了、链路断了、STM32挂了，结果都是"一直推"。
 * 所以它的进入序列自带限流（先压current_lim再进模式），
 * 退出自带归零（先给0力矩再登记停止）。
 *
 * 受理条件：必须在**位置保持**中（先按P），即关节已经在闭环里被人控制着。
 * 一旦受理，位置模式就被放弃（position_requested清零）——
 * 力矩模式结束后回到IDLE，想回位置保持要重新按P。
 *
 * current_lim_a是**必须**的，没有默认值：给的数在进模式之前就发给驱动器。
 * 驱动器侧那道vel_limit在力矩模式下不一定生效
 * （取决于enable_torque_mode_vel_limit，CAN改不了），所以本模块
 * 另外挂了一道转速越限判定，阈值取该电机配置的速度上限。
 *
 * **进力矩模式会让关节先变软**：进入序列是IDLE→切模式→给0力矩→闭环，
 * 所以从闭环那一刻到给上力矩之间，电机是不出力的。
 * 有重力负载的关节会往下掉。这不是缺陷，是"接管位置环"的代价。
 */
MotorManager_Result MotorManager_StartTorqueMode(
    uint8_t node_id,
    float torque_nm,
    uint32_t duration_ms,
    float current_lim_a);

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
 * 返回MOTOR_MGR_GROUP_REJECTED时，整组一帧未发，fail_reason/fail_index给出
 * 第一台不通过的原因和下标，sent_count必定为0。
 * 返回MOTOR_MGR_GROUP_SENDING时，整组已受理、帧将按节拍陆续发出，
 * 三个出参分别是0/0/0——此时**还没有任何一帧出去**，所以没有失败可报，
 * 进度要看GroupSendProgress，结果要看GROUP_SENT/GROUP_INCOMPLETE事件。
 *
 * 同一时刻只受理一组。上一组还在发时再次调用返回
 * fail_reason=MOTOR_MGR_REJECTED_GROUP_BUSY，不影响正在进行的那一组。
 *
 * 三个出参都可以传NULL。CAN发送不是原子操作：中途失败时，
 * 之前已经入队的帧无法撤回，那些电机照常执行自己的目标。
 */
MotorManager_GroupOutcome MotorManager_SetGroupPositions(
    const MotorManager_GroupTarget *targets,
    uint8_t count,
    MotorManager_Result *fail_reason,
    uint8_t *fail_index,
    uint8_t *sent_count);

/* 查询当前这一组GROUP的发送进度。
 * sent/total给出已入队的帧数和本组目标总数，两个出参都可以传NULL。
 * 返回1表示此刻有一组正在发送（sent < total），返回0表示没有在发的组。
 * 同步、只读、不发送任何CAN帧，可以在主循环里随便调。
 *
 * 它回答的是"整组命令执行中"这半句，和MotorManager_Status里
 * position_commanded/position_arrived回答的"这一台到没到位"是两件事：
 * 帧发完（GROUP_SENT）远早于电机到位（POSITION_REACHED）。
 */
uint8_t MotorManager_GroupSendProgress(uint8_t *sent, uint8_t *total);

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
 * 急停
 *
 * 这是**软件**急停：它依赖本模块还在跑、CAN还在发。
 * 它挡不住"MCU已经卡死"和"驱动器自己失控"这两种情况——那两种只有
 * 切断驱动器动力电的硬件回路才挡得住。两条都要有，不是二选一。
 *
 * 为什么放在管理层而不是按键那一侧：急停要做的事和另两道运行期保护
 * 完全一样（登记停止、取消在途的启动、等IDLE确认），只是触发源不同。
 * 把这个动作再实现一遍，等于给"怎么停下来"留了第二条路径，
 * 而两条路径迟早会不一致——不一致的那一天，其中一条是错的。
 *
 * 和另两道保护的关键区别：**急停不挑对象**。
 * 越限和主机失联都是"某个条件成立"，所以只对runnning中的电机动手；
 * 急停是"人说要停"，它没有任何理由相信任何一台电机的软件状态是对的，
 * 所以它请求停止的范围是**全部已配置节点**（仍然受"从没出现过就不发帧"
 * 那道保护约束，见RequestStopAll）。
 *
 * 和另两道保护一样：只锁存、只登记停止，**不做任何自动恢复**。
 * 解除之后所有电机都停在IDLE、且位置模式下零点仍在，
 * 但一切重新启动都要操作者显式下命令。
 * ------------------------------------------------------------------ */

/* 请求急停：置锁存标记，并对全部已配置节点登记停止流程。
 * 重复调用无副作用（停止流程已在处理中的不会重复登记）。
 *
 * 本接口**不检查参数、不检查在线、不看是否已经在停**——它是最后一道
 * 操作者意图，任何前置判断都可能正好挡住那一次真正的急停。
 * 唯一的前置条件仍然是模块已就绪（未就绪时没有可用的总线句柄）。
 * 同步接口，异步结果看事件和IDLE_CONFIRMED。
 */
void MotorManager_RequestEmergencyStop(void);

/* 解除急停锁存，之后允许重新启动。
 *
 * **本接口只清标记，不判断现场是否安全**——那是操作者的责任，
 * 也是为什么它必须是一个显式的、单独的调用，而不是"再按一下按键"：
 * 同一个按键既锁存又解除，等于给误触留了个入口。
 *
 * 调用方若从物理按键解除，应当先确认按键已经松开（电平判断），
 * 否则会出现"手还按着，锁存却解除了"这一瞬间。
 *
 * 已登记的停止流程不受影响，会照常走完。
 * 同步、不发送任何CAN帧。
 */
void MotorManager_ClearEmergencyStop(void);

/* 急停是否处于锁存状态。返回1表示所有控制接口（停止除外）都会被拒绝。
 * 同步、只读。
 */
uint8_t MotorManager_IsEmergencyStopped(void);

/* ------------------------------------------------------------------
 * 主机链路看门狗
 *
 * 驱动器会一直保持最后收到的那条速度命令，直到收到新的为止——这是协议
 * 决定的，不是缺陷。所以上位机一旦不说话了（进程崩溃、线掉了、发到一半
 * 停了），电机就会按最后的速度一直转下去，没有任何东西会拦它。
 *
 * 本组接口让管理层自己盯着这条链路：应用层每收到一条主机命令就喂一次狗，
 * 超时之后对每台还在运行的电机自动登记停止流程，并送HOST_LOST事件。
 *
 * 为什么放在管理层而不是串口层：保护动作要用的是这里的启停状态机
 * （RequestStop、停止确认、run_requested），放在串口层就得把这些再实现一遍；
 * 而且以后换成Jetson的二进制协议时，保护逻辑一行都不用改，只换喂狗的人。
 * 管理层仍然不认识UART——它只知道"有人喂过狗"和"多久没喂了"。
 *
 * 默认**不启用**（超时为0），因为当前的主机就是串口终端：手动敲一条命令后
 * 就不再输入了，若默认启用，每次速度启动都会在半秒后被自己停掉。
 * 接Jetson时应当启用，并把"按固定频率发的心跳命令也要喂狗"写进协议。
 * ------------------------------------------------------------------ */

/* 设置主机失联超时，单位ms。传0表示不启用。
 * 建议Jetson链路取500ms：比CAN心跳超时(1000ms)更紧，因为主机链路是
 * 主动轮询的，静默本身就说明有问题。
 *
 * 每次调用都会把计时重新开始，所以"启用"这个动作本身不会被立刻判定为超时。
 * 未就绪时也接受设置，值会保留到Init之后生效。同步、不发送任何CAN帧。
 */
void MotorManager_SetHostTimeout(uint32_t timeout_ms);

/* 读取当前的主机失联超时，单位ms，0表示未启用。同步、只读。 */
uint32_t MotorManager_GetHostTimeout(void);

/* 喂狗：告诉管理层"主机还活着"。
 * 应用层应当在每收到一条完整的主机命令后调用一次，包括那些因为参数非法
 * 而被拒绝的命令——链路是通的，这一点比命令本身对不对更重要。
 * 只有在超时设为非0时才有意义。同步、不发送任何CAN帧。
 */
void MotorManager_NotifyHostAlive(void);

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
