#ifndef IMU_FOLLOW_H
#define IMU_FOLLOW_H

#include <stdint.h>

/* 单关节的"手持IMU → 电机位置"跟随。
 *
 * ==================================================================
 * 这一轮它是什么，不是什么
 * ==================================================================
 * 是：把IMU的姿态变化按一个固定比例映射成**一台**电机的位置目标，
 *     用驱动器自己的位置环去执行，用来在台架上验证轴向、增益和符号。
 *
 * 不是：不是人体助力，不是力矩控制。本模块**不碰** FF / TQ 两条力矩
 *     路线，也不解析任何力矩语义——它只会调用MotorManager_SetPosition。
 *     这是刻意的：力矩那条路没有一层会自动收手，"跟错方向"在位置模式下
 *     的后果是被驱动器拽着走，在力矩模式下是持续往一个方向出力。
 *
 * 参数（增益0.5、偏移±15°、速率10°/s……）是**台架演示初值**，
 * 不宣称是人体安全参数。戴人之前这一整套都要重做。
 *
 * ==================================================================
 * 分层
 * ==================================================================
 * 本模块不认识DM_IMU，也不认识UART：
 *   - 姿态由ImuFollow_AttitudeProvider注入，正常固件里接的是IMU演示层的
 *     只读快照；**本模块自己不去读CAN FIFO**——一个硬件RX FIFO只能有一个
 *     读取入口，抢帧的后果是电机和IMU都时好时坏（见MotorManager_
 *     RegisterAuxFrame的注释）。
 *   - 输出走可设置的sink，默认什么都不打。不打印的模块才能在测试里
 *     静默跑，也才能在没有串口的构建里链接。
 * 协议解码留在DM_IMU，命令解析和打印留在本模块，应用入口只做转发。
 */
typedef struct
{
    /* 1=IMU演示层的分流登记成功。为0表示本模块无论怎么读都拿不到姿态。
     * **它只表示"接入就绪"，不表示IMU在线。** */
    uint8_t  attached;
    /* 1=曾经收到过合法欧拉角帧。用来把"从没接上"和"接上又断了"分开。 */
    uint8_t  received;
    /* 提供方自己那套窗口（诊断口径，DM_IMU_STALE_MS=500ms）下的新鲜度。
     * **控制决策不要用它**——本模块有自己的200ms窗口，见下面的说明。 */
    uint8_t  fresh;
    /* 距最近一帧的毫秒数。UINT32_MAX=从未收到过，不是"很久以前"。 */
    uint32_t age_ms;
    /* 欧拉角更新序号。每收到一帧加一，用来判断"这是不是新数据"。 */
    uint32_t seq;
    /* 累计合法欧拉角帧数。"只收到过一帧"和"一直在收"靠它分开。 */
    uint32_t frames;

    /* 姿态角，单位deg。received为0时是0，不代表真实姿态。 */
    float    roll_deg;
    float    pitch_deg;
    float    yaw_deg;
} ImuFollow_Attitude;

/* 姿态来源。返回1表示out已填好，返回0表示当前拿不到（未接入等）。
 * **必须是非阻塞的**：它在主循环里被调用，里面不能有等待。 */
typedef uint8_t (*ImuFollow_AttitudeProvider)(ImuFollow_Attitude *out,
                                              void *user);

/* 输出sink。传NULL表示不输出任何东西（测试和无声构建用）。 */
typedef void (*ImuFollow_Output)(const char *text);

/* ------------------------------------------------------------------
 * 参数
 *
 * 全部集中在配置结构体里，是为了让"台架初值"这件事在代码里看得见：
 * 这些数**没有一个是安全参数**，明天要按现场手感调的就是这几项。
 * ------------------------------------------------------------------ */

/* 增益：IMU变化1°，电机目标变化这么多度。0.5表示IMU转20°、电机走10°。 */
#define IMU_FOLLOW_DEFAULT_GAIN               0.5f
/* 相对启动位置的偏移上限，度。与电机的绝对角度限位**取交集**。 */
#define IMU_FOLLOW_DEFAULT_OFFSET_LIMIT_DEG   15.0f
/* 目标变化速率上限，度/秒。低于这个速度的指令才是"跟手"的；
 * 调大它等于让目标能一步跳出去，是这一轮最不该先动的一项。 */
#define IMU_FOLLOW_DEFAULT_RATE_DEG_S         10.0f
/* 控制调度周期，毫秒。20ms=50Hz，比驱动器位置环慢得多，
 * 但比人手快——这一轮要的是"跟得上"，不是"跟得紧"。 */
#define IMU_FOLLOW_DEFAULT_CONTROL_PERIOD_MS  20U
/* 欧拉角失效阈值，毫秒。
 *
 * **和诊断显示的500ms不是一回事，别混**：
 *   500ms（DM_IMU_STALE_MS）是**显示**口径。IMU STREAM 那一行、
 *     IMU STATUS 里的 valid/link 都按它算，目的是"这条数据还值不值得
 *     打在屏幕上"。10ms上报时500ms=丢了50帧，那时候才说STALE。
 *   200ms（这一项）是**控制**口径。10ms上报时200ms=连丢20帧，
 *     对运动控制来说已经太久了——位置目标会停在旧值上不动。
 * 两个窗口服务两件事，所以是两个数，不是一个数两处用。
 */
#define IMU_FOLLOW_DEFAULT_STALE_MS           200U
/* 姿态工作范围，度。**这是首版刻意划的软边界，不是传感器量程**：
 * 欧拉角在pitch接近±90°时会退化成奇异的，roll/yaw在那附近一起失去意义。
 * 超出这个范围就退出跟随，而不是继续拿一个已经不可信的角度去算目标。 */
#define IMU_FOLLOW_DEFAULT_AXIS_RANGE_DEG     60.0f
/* pitch的硬保护：不论跟的是哪个轴，|pitch|超过它一律退出。
 * 跟roll时尤其要它——pitch到90°附近，roll本身就没有定义。 */
#define IMU_FOLLOW_DEFAULT_PITCH_GUARD_DEG    75.0f
/* 单个控制周期内姿态允许的最大跳变量，度。20ms内30°=1500°/s，
 * 手腕做不到，所以超出它基本只有两种可能：报文解错、或者IMU被撞了。
 * 两种都不该继续往下跟。 */
#define IMU_FOLLOW_DEFAULT_JUMP_LIMIT_DEG     30.0f
/* 电机反馈允许的最大年龄，毫秒。比管理层的FEEDBACK_TIMEOUT_MS(500)更紧：
 * 500ms是"这条反馈还算不算有效"，300ms是"我愿不愿意拿它当控制依据"。 */
#define IMU_FOLLOW_DEFAULT_FEEDBACK_MAX_AGE_MS 300U
/* 启用时允许的关节速度上限，度/秒。超过它说明这台电机**正在动**，
 * 多半是上一条POS还没走完。这时候START会有两个问题：
 *   1. 参考位置捕获的是一个移动中的值，一开始就跟错了地方；
 *   2. 新目标会盖掉那个还没走完的运动——操作者发过的那条POS就这么没了。
 * 所以要求它先停下来再启用。
 *
 * 3°/s是"基本不动"的量级：减速比8、输出轴3°/s对应电机轴0.067转/秒，
 * 肉眼看就是停着的。**只在这条路径的启用时刻检查**，
 * 跟随跑起来之后目标本来就在10°/s地动，那时再查等于自己把自己掐掉。 */
#define IMU_FOLLOW_DEFAULT_STILL_DEG_S 3.0f
/* 持续发送失败多久后退出，毫秒。
 * 判据是"连续失败"，不是"失败过一次"：偶尔一次TX_BUSY在1Mbps、
 * 3格发送FIFO的总线上是正常现象，下一拍就发得出去。
 * 500ms=连续25个控制周期都没发出去，那是真出问题了。 */
#define IMU_FOLLOW_DEFAULT_TX_FAIL_TIMEOUT_MS 500U
/* 目标死区，度。变化不到它就不发帧：操作者手不动的时候不该每20ms
 * 往总线上丢一条一模一样的目标。0.05°远小于人能感觉到的分辨力。 */
#define IMU_FOLLOW_DEFAULT_DEADBAND_DEG       0.05f
/* 启用后的"武装"窗口，毫秒。这段时间里只观察不发目标，
 * 用来确认欧拉角是**持续**在来的，而不是刚好卡着一帧。 */
#define IMU_FOLLOW_DEFAULT_ARM_MS             300U
/* 武装窗口内至少要看到几个新帧才算"一直在收"。100Hz下300ms内有约30帧，
 * 要2帧是极宽的判据——它挡的是"一帧都没再来"，不是"帧率不够"。 */
#define IMU_FOLLOW_DEFAULT_ARM_MIN_FRAMES     2U
/* 启动时要求的最小累计帧数。挡的是"上电以来只偶然收到过一两帧"就START。
 * 100Hz下10帧=100ms的历史。 */
#define IMU_FOLLOW_DEFAULT_START_MIN_FRAMES   10U

typedef struct
{
    float    gain;
    float    offset_limit_deg;
    float    target_rate_deg_s;
    uint32_t control_period_ms;
    uint32_t euler_stale_ms;
    float    axis_range_deg;
    float    pitch_guard_deg;
    float    jump_limit_deg;
    uint32_t feedback_max_age_ms;
    float    still_deg_s;
    uint32_t tx_fail_timeout_ms;
    float    deadband_deg;
    uint32_t arm_ms;
    uint32_t arm_min_frames;
    uint32_t start_min_frames;
} ImuFollow_Config;

/* 跟随状态。 */
typedef enum
{
    IMU_FOLLOW_IDLE = 0,  /* 没在跟随。可能是从没启用过，也可能是显式OFF */
    IMU_FOLLOW_PREVIEW,   /* 只算不发的预演，用来确认轴向和增益 */
    IMU_FOLLOW_ACTIVE,    /* 跟随中，会真的下发位置目标 */
    IMU_FOLLOW_FAULT,     /* 异常退出，原因锁存，等待OFF清掉 */
} ImuFollow_State;

/* 跟随的轴。首版不用YAW：yaw是绕重力轴的角，手持时它最容易漂，
 * 而这一轮要验的是"轴向和符号对不对"，用一个容易漂的轴去验只会多一层噪声。 */
typedef enum
{
    IMU_FOLLOW_AXIS_PITCH = 0,
    IMU_FOLLOW_AXIS_ROLL,
} ImuFollow_Axis;

/* 退出原因。**锁存**：退出之后一直保留到下一次START或OFF，
 * 因为现场最常问的就是"它刚才为什么停了"。 */
typedef enum
{
    IMU_FOLLOW_EXIT_NONE = 0,
    IMU_FOLLOW_EXIT_OPERATOR_OFF,     /* 操作者FOLLOW OFF */
    IMU_FOLLOW_EXIT_OPERATOR_STOP,    /* 操作者对受控节点发X或STOP ALL */
    IMU_FOLLOW_EXIT_IMU_NOT_ATTACHED, /* IMU分流没登记上 */
    IMU_FOLLOW_EXIT_IMU_NEVER,        /* 从来没收到过合法欧拉角 */
    IMU_FOLLOW_EXIT_EULER_STALE,      /* 欧拉角超过200ms没更新 */
    IMU_FOLLOW_EXIT_EULER_INVALID,    /* 欧拉角不是有限数 */
    IMU_FOLLOW_EXIT_IMU_RANGE,        /* 姿态越过首版工作范围或pitch保护 */
    IMU_FOLLOW_EXIT_IMU_JUMP,         /* 一个周期内姿态跳变超过阈值 */
    IMU_FOLLOW_EXIT_OFFLINE,          /* 节点心跳超时 */
    IMU_FOLLOW_EXIT_FEEDBACK,         /* 位置反馈不新鲜 */
    IMU_FOLLOW_EXIT_AXIS_ERROR,       /* 驱动器上报错误 */
    IMU_FOLLOW_EXIT_NO_ZERO,          /* 软件零点不在（掉了线或没按过Z） */
    IMU_FOLLOW_EXIT_NOT_POSITION,     /* 不在位置保持/闭环里 */
    IMU_FOLLOW_EXIT_STOPPED,          /* 停止流程在跑，或停止未确认 */
    IMU_FOLLOW_EXIT_TORQUE,           /* 该节点上有力矩在下发 */
    IMU_FOLLOW_EXIT_ESTOP,            /* 急停锁存 */
    IMU_FOLLOW_EXIT_HOST_LOST,        /* 主机看门狗导致的停止 */
    IMU_FOLLOW_EXIT_LIMIT,            /* 绝对限位与偏移上限没有交集 */
    IMU_FOLLOW_EXIT_TARGET_REJECTED,  /* SetPosition返回了预期之外的原因 */
    IMU_FOLLOW_EXIT_TX_TIMEOUT,       /* 连续发送失败超过超时 */
} ImuFollow_ExitReason;

/* 状态副本。用来打印，也可用于测试断言。 */
typedef struct
{
    uint8_t  state;            /* ImuFollow_State */
    uint8_t  node_id;          /* 受控节点；没在跟随时为0 */
    uint8_t  axis;             /* ImuFollow_Axis */
    int8_t   direction;        /* +1或-1 */

    float    imu_ref_deg;      /* START时捕获的IMU参考姿态 */
    float    motor_ref_deg;    /* START时捕获的电机参考角度 */
    float    imu_now_deg;      /* 最近一次读到的IMU姿态 */
    float    imu_rel_deg;      /* 相对参考的姿态变化，已解环绕，未乘方向和增益 */
    float    target_calc_deg;  /* 限幅、限速之后算出来的目标 */
    float    last_sent_deg;    /* **最近一次真正入队**的目标 */

    uint32_t imu_age_ms;       /* 最近一次读到的欧拉角年龄 */
    uint32_t imu_seq;          /* 最近一次读到的更新序号 */
    uint32_t motor_feedback_tick;

    uint32_t control_ticks;    /* 控制周期计数 */
    uint32_t sent_frames;      /* 成功入队的目标帧数 */
    uint32_t busy_frames;      /* TX_BUSY次数 */
    uint32_t reject_frames;    /* 其它拒绝次数 */

    uint8_t  last_result;      /* 最近一次MotorManager_Result */
    uint8_t  exit_reason;      /* ImuFollow_ExitReason，锁存 */
    uint8_t  stop_requested;   /* 1=退出时已对受控节点请求过停止 */
} ImuFollow_Status;

/* ------------------------------------------------------------------
 * 接口
 * ------------------------------------------------------------------ */

/* 初始化。cfg传NULL用默认参数。provider必须非NULL，否则本模块
 * 永远拿不到姿态，START会被拒。
 *
 * **本接口不会自动启用跟随。** 没有任何"上电自动开始"的路径，
 * 也没有"IMU重连后自动恢复"的路径——这是刻意的，见Process的注释。
 */
void ImuFollow_Init(const ImuFollow_Config *cfg,
                    ImuFollow_AttitudeProvider provider,
                    void *user);

/* 设置输出sink，传NULL关闭输出。可在任意时刻调用。 */
void ImuFollow_SetOutput(ImuFollow_Output sink);

/* 串口命令入口。args是"FOLLOW"之后的那段原文。
 *   FOLLOW PREVIEW <ID> <AXIS> <DIR>
 *   FOLLOW START   <ID> <AXIS> <DIR>
 *   FOLLOW STATUS
 *   FOLLOW OFF
 * 命令本身不发送CAN帧；只有START之后的Process才会。
 */
void ImuFollow_HandleCommand(char *args);

/* 主循环里周期调用。未启用时立刻返回，不做任何事。
 *
 * **它不喂主机看门狗。** 跟随是本地闭环，不是主机在说话；
 * 拿内部循环去刷新"主机还活着"这个判断，等于把看门狗变成摆设——
 * 主机真的掉线时就没人能停下来了。所以WD启用时跟随期间仍需
 * 主机自己定期发命令，否则超时后跟随会被HOST_LOST停掉（这是对的）。
 */
void ImuFollow_Process(void);

/* 是否正在跟随（**会真的发目标**）。命令仲裁用它：
 * 跟随时对这台电机的冲突命令要被挡下。 */
uint8_t ImuFollow_IsActive(void);

/* 是否占着（ACTIVE或PREVIEW）。**打印让路用它**：
 * PREVIEW不发帧，但它每一拍都在打自己的预览行，
 * 和motor_test的轮转STATUS叠在一起会互相插花，两边的数都对不上。 */
uint8_t ImuFollow_IsEngaged(void);

/* 当前受控的节点号；没在跟随时返回0xFF。
 * 命令仲裁用它：跟随时对这台电机的冲突命令要被挡下。 */
uint8_t ImuFollow_ControlledNode(void);

/* 外部停止动作（X <受控节点> / STOP ALL / 板载急停）发生时由应用层转告。
 *
 * **它只取消跟随、锁存原因，不自己请求停止**——调用方正在做这件事，
 * 再发一条只是同一件事做两遍。这也正是它和内部异常退出的分工：
 * 异常退出（IMU断了、电机掉了）没人会去停电机，必须本模块自己发；
 * 操作者按下的停止，本模块只管别在它后面接着发目标。
 */
void ImuFollow_NotifyExternalStop(void);

/* 主机看门狗判定失联时由应用层转告。
 * 它只是一个提前量：失联本身会让管理层登记停止，那之后本模块自己
 * 也会因stop_pending退出，但报出来的原因会是"停止中"而不是"主机失联"，
 * 现场看这两个原因要做的事完全不一样，所以分开报。
 */
void ImuFollow_NotifyHostLost(void);

/* 取状态副本。out为NULL时什么都不做。同步、只读。 */
void ImuFollow_GetStatus(ImuFollow_Status *out);

/* 退出原因的英文短语，用于串口输出。 */
const char *ImuFollow_ExitText(uint8_t reason);

#endif
