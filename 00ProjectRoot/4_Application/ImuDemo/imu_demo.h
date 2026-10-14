#ifndef IMU_DEMO_H
#define IMU_DEMO_H

#include <stdint.h>

/* DM-IMU-L1 的串口演示层。
 *
 * 职责只有两件：把非电机报文接到设备层、按串口命令打印。
 * 它**不调用任何电机控制接口**，也不读写任何电机状态——
 * IMU的数据变化、断线、重连都不会产生电机运动指令。
 *
 * 采样与打印是分开的两条路径：
 *   采样 由CAN收帧驱动，每来一帧处理一帧，与打印频率无关；
 *   打印 由主循环按固定周期触发，IMU STREAM OFF时只停打印、不停接收。
 */

/* 上电初始化。注册分流回调并复位设备层。
 * 注册失败（槽位满等）只打印一行提示，**不返回错误**：
 * 没有IMU不影响原来的八电机功能，不该因此让整机起不来。
 */
void IMU_Demo_Init(void);

/* 主循环里周期调用：刷新新鲜度标记、按需输出STREAM打印。
 * 不使用阻塞等待，不在中断上下文里printf。
 */
void IMU_Demo_Process(void);

/* 串口命令入口。args是"IMU"之后的那段原文。
 * 支持：STATUS / STREAM ON / STREAM OFF。命令本身不发任何CAN帧。
 */
void IMU_Demo_HandleCommand(char *args);

/* 是否正在周期打印。状态行打印用它让路，避免两路输出叠在一起刷屏。 */
uint8_t IMU_Demo_IsStreaming(void);

/* ------------------------------------------------------------------
 * 只读快照
 *
 * IMU实例私有在本模块里，其它模块一律通过这个结构体拿副本，
 * 不存在指向内部状态的可写指针。
 *
 * 几件刻意的设计：
 *   - **取快照不刷新任何时间戳**。新鲜度由"最近一帧的接收时刻"和
 *     调用方给的now现算，所以"读一次"不会被算成"收到一帧"。
 *     这也是为什么它不调用DM_IMU_Refresh：那个函数会改valid字段，
 *     虽然不改last_tick，但让一个只读接口去写状态本身就是隐患。
 *   - **每类数据各自报新鲜度**。在线判定、诊断显示、控制决策用的
 *     时间窗很可能不一样，所以这里给的是**原始年龄**，
 *     由调用方按自己的窗口判断，而不是在这里替它定死一个阈值。
 *   - **registered只表示"分流登记成功"**，即本模块已就绪能收到报文了。
 *     它和"IMU在线"是两件事：登记成功而模块没接上时，它照样是1。
 *     真正表示在线的只有euler_received/age这些由实际收帧产生的字段。
 * ------------------------------------------------------------------ */
typedef struct
{
    /* 模块接入是否就绪：1=分流回调登记成功。
     * 为0时后面所有字段都无意义——收帧路径根本没接上。 */
    uint8_t  registered;

    /* 是否至少有一类数据在DM_IMU_STALE_MS(500ms)窗口内。
     * 注意这是**整体**在线，判定单类数据能不能用**不能**看它。 */
    uint8_t  online;
    /* 是否曾经收到过任何一类合法数据。用来区分"从没接上"和"接上又断了"。 */
    uint8_t  ever_received;

    /* ---- 欧拉角（姿态）这一类 ---- */
    uint8_t  euler_received;   /* 曾经收到过合法欧拉角帧 */
    uint8_t  euler_fresh;      /* 在DM_IMU_STALE_MS窗口内（诊断口径，500ms） */
    uint32_t euler_age_ms;     /* 距最近一帧的毫秒数；UINT32_MAX=从未收到 */
    uint32_t euler_last_tick;  /* 最近一帧的接收时刻，原始值 */
    uint32_t euler_seq;        /* 欧拉角更新序号，每收到一帧加一 */
    uint32_t euler_frames;     /* 累计合法欧拉角帧数 */

    /* 姿态角，单位deg。received为0时是0，不代表真实姿态。 */
    float    roll_deg;
    float    pitch_deg;
    float    yaw_deg;
} IMU_Demo_Snapshot;

/* 取一份只读快照。out为NULL或模块尚未接入时返回0，此时out不被写入。
 * 同步、只读、不发CAN帧、不刷新任何接收时间。
 */
uint8_t IMU_Demo_GetSnapshot(IMU_Demo_Snapshot *out);

#endif
