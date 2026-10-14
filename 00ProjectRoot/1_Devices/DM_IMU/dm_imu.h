#ifndef DM_IMU_H
#define DM_IMU_H

#include <stdint.h>
#include "bsp_can.h"

/* DM-IMU-L1 的CAN接收解析层。
 *
 * 这一层只做两件事：把报文解成物理量、把"每一类数据各自什么时候来过"
 * 记下来。不打印、不发帧、不碰任何电机接口——它连MotorManager都不认识，
 * 这样Jetson那边复用同一个模块时不用把电机管理一起搬过去。
 *
 * ==================================================================
 * 协议依据（写死在这里，换版本必须重新核对，不要凭印象跨版本套用）
 * ==================================================================
 *   依据手册：DM-IMU-L1 六轴惯性测量单元使用说明书 V1.3
 *   手册日期：2026-09-22
 *   对应固件：2.0.3.0（硬件版本 V10 / V11，由软件自动识别）
 *   引用条款：CAN通信（经典标准帧、DLC固定8、设备接收用从机ID、
 *             主动上报与读取结果用主机ID）、表B-1 CAN数据帧类型、
 *             表B-2 CAN数据解码范围
 *
 *   对照过的旧版本：DM-IMU-L1 六轴 IMU 模块使用说明书 V1.2（2025-12-05）
 *
 *   两份在**数据帧解析上是兼容的**——已逐项核对：类型码1..4相同、
 *   小端序相同、欧拉角顺序都是 俯仰/偏航/横滚、映射范围完全相同
 *   （加速度±235.2、角速度±34.88、俯仰±90、偏航/横滚±180、
 *   四元数14位±1.0）、接收用从机ID/上报用主机ID的语义相同。
 *   但有两处实质差异，跨版本套用一定会错：
 *
 *     1) 上报速率的**单位**变了。
 *        V1.2 规格表写的是"输出频率 100-1000Hz 可调"；
 *        V1.3 写的是"主动上报周期与USB共用，范围 1 ～ 1000 ms"。
 *        同一个数字在两版里差1000倍——按V1.2填100再按V1.3理解，
 *        实际得到的是100ms一帧而不是100Hz。本模块按**毫秒周期**理解。
 *
 *     2) V1.2 有一整张 RID 寄存器表（0x00~0xFF），其中 RID:0x0F
 *        "输出数据选择"标注"当前固件不支持修改"；V1.3 **整张寄存器表
 *        都不存在了**，配置管理命令被明确排除在说明书之外。
 *        所以"0x0F不支持修改"**不是当前项目的约束**，本项目也不依赖
 *        任何寄存器写入。输出选择、上报周期、通信类型与波特率、
 *        从机ID与主机ID，全部由厂家上位机配置。
 *
 * 本层**只接收**：不发请求帧、不读写寄存器、不改模块配置。
 * 配置一律在厂家上位机上改完、重新上电，STM32这边只负责收。
 */

/* 每类传感器数据独立维护一套新鲜度状态。
 * 加速度和角速度、欧拉角是三个独立的报文，任何一个都可能单独停掉，
 * 所以"加速度还在更新"完全不能说明"欧拉角还新鲜"。
 */
typedef enum
{
    DM_IMU_CH_ACCEL = 0, /* 类型1 加速度 */
    DM_IMU_CH_GYRO,      /* 类型2 角速度 */
    DM_IMU_CH_EULER,     /* 类型3 欧拉角 */
    DM_IMU_CH_COUNT
} DM_IMU_ChannelId;

/* 收帧结果。用来把"不是给我的帧"和"给我的帧但内容不合法"分开，
 * 前者不该计进IMU的错误统计，后者才要。
 */
typedef enum
{
    DM_IMU_RX_OK = 0,      /* 本模块的传感器帧，已更新对应通道 */
    DM_IMU_RX_UNUSED_TYPE, /* 类型4 四元数：合法帧，本轮不解码，不算错误 */
    DM_IMU_RX_OTHER_TYPE,  /* 1..4之外的类型：不更新任何数据，单独计数 */
    DM_IMU_RX_FOREIGN,     /* 总线或ID不是本模块的 */
    DM_IMU_RX_BAD_LENGTH   /* 是本模块的ID但长度不是8 */
} DM_IMU_RxResult;

/* 单个通道的新鲜度状态。 */
typedef struct
{
    uint8_t  received;  /* 曾经收到过合法帧。一旦置1不再清，用来区分"从没来过"和"来过又断了" */
    uint8_t  valid;     /* 最近一帧仍在超时窗口内（由DM_IMU_Refresh维护） */
    uint32_t last_tick; /* 最近一次合法帧的接收时刻 */
    uint32_t frames;    /* 该类型累计合法帧数 */
    uint32_t seq;       /* 每更新一次自增。与frames同增同减，调用方想比对"这一轮有没有新值"用它 */
} DM_IMU_Channel;

/* 姿态角的三个分量，按人读的习惯排：roll→pitch→yaw。
 * **注意这个顺序和报文里的顺序不一样**，报文里是 俯仰、偏航、横滚。
 */
#define DM_IMU_ROLL  0
#define DM_IMU_PITCH 1
#define DM_IMU_YAW   2

typedef struct
{
    /* 三轴加速度，单位m/s²。是表B-2的映射结果，**不是传感器实际量程**。 */
    float accel_mps2[3];
    /* 类型1顺带带的温度，单位℃，整数。不是独立通道，不单独计新鲜度。 */
    int8_t temperature_c;
    /* 三轴角速度，单位rad/s。同样是映射值，不是陀螺真实量程。 */
    float gyro_rad_s[3];
    /* 欧拉角，单位度，下标用 DM_IMU_ROLL / PITCH / YAW。 */
    float euler_deg[3];
} DM_IMU_Data;

typedef struct
{
    uint8_t           bus_index; /* 只需要收这一条总线 */
    uint16_t          rx_id;     /* 接收用的完整11位标准帧ID，即主机ID(MST_ID) */
    DM_IMU_Channel    ch[DM_IMU_CH_COUNT];
    DM_IMU_Data       data;

    /* 统计。分得比较细是因为"IMU没数据"有好几种完全不同的原因，
     * 合成一个数字就分不出来了。
     */
    uint32_t sensor_frames;      /* 三类的合法帧总数 */
    uint32_t quat_frames;        /* 类型4：合法但本轮不解码 */
    uint32_t other_type_frames;  /* 1..4之外的类型（含配置读写应答） */
    uint32_t bad_length_frames;  /* 本模块ID但长度不对 */
    uint32_t foreign_frames;     /* 不是给本模块的帧，只是路过 */
} DM_IMU;

/* 判定"陈旧"的时间窗。超过它就认为该类数据不再新鲜。
 * 默认上报周期远小于这个值（100Hz时是10ms），留出的余量是为了容忍
 * 总线拥塞和主循环偶尔的延迟，不是为了掩盖真的断流。
 */
#define DM_IMU_STALE_MS 500U

/* 复位本地结构体并记下"该收哪条总线上的哪个ID"。
 *
 * **它成功执行不代表IMU在线。** 这里做的是纯粹的本地准备，
 * 一次总线访问都没有：总线上有没有这台设备、ID配得对不对、
 * 模块有没有在主动上报，这件事它一概不知道也无法知道。
 * 在线与否只由后面的收帧结果决定，别拿"Init跑过了"当在线证据。
 */
void DM_IMU_Init(DM_IMU *imu, uint8_t bus_index, uint16_t rx_id);

/* 处理一帧。now为毫秒时戳，由调用方给（中断里不要调它）。
 * 校验顺序是 总线 → ID → 长度 → 类型：先确认这帧是不是我的，
 * 再确认内容对不对，否则别人的坏帧会记到IMU头上。
 */
DM_IMU_RxResult DM_IMU_HandleFrame(DM_IMU *imu, uint8_t bus_index,
                                   const BSP_CAN_Frame *frame, uint32_t now);

/* 按now刷新各通道的valid标记。必须周期性调用，否则valid只增不减。
 * 它不修改last_tick——"读取当前值"不是"收到新数据"。
 */
void DM_IMU_Refresh(DM_IMU *imu, uint32_t now);

/* 某通道的数据年龄，单位ms。从没收到过时返回UINT32_MAX。 */
uint32_t DM_IMU_AgeMs(const DM_IMU *imu, DM_IMU_ChannelId id, uint32_t now);

/* 某通道当前是否新鲜。等价于"收到过 且 未超时"。 */
uint8_t DM_IMU_IsFresh(const DM_IMU *imu, DM_IMU_ChannelId id, uint32_t now);

/* 是否在线：至少有一类数据在超时窗口内。
 * 只由"收到过符合当前协议的帧且未过期"决定，与Init是否调用过无关。
 */
uint8_t DM_IMU_IsOnline(const DM_IMU *imu, uint32_t now);

/* 是否曾经收到过任何一类合法数据。
 * 用来把"从来没接上"和"接上过又断了"分开——这两种情况在valid全为0
 * 这一点上是完全一样的，只看valid会把它们混成一个现象。
 */
uint8_t DM_IMU_HasEverReceived(const DM_IMU *imu);

/* 通道名，用于串口输出。 */
const char *DM_IMU_ChannelName(DM_IMU_ChannelId id);

#endif
