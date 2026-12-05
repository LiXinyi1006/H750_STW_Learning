#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include <stdint.h>

/* 电机固定配置表：描述"这台电机是怎么装的"，上电后不再变化。
 *
 * 这里只放固定参数。软件零点、反馈值、启停进度都属于运行状态，
 * 由MotorManager私有持有，绝不能混进本表——否则换一台机器、
 * 改一次零点就要重新编译配置，而且配置表不再是只读的。
 *
 * 配置表本身不访问任何硬件、不依赖CAN句柄，可以先校验再使用：
 * MotorManager在启动CAN和绑定电机之前调用MotorConfig_Validate，
 * 校验不通过就直接保持未就绪，避免拿着非法配置去索引CAN句柄数组。
 */

/* 一次最多配置多少台电机 */
#define MOTOR_CONFIG_MAX_NODES   8U

/* 两条CAN总线：下标0对应FDCAN1，下标1对应FDCAN2 */
#define MOTOR_CONFIG_BUS_COUNT   2U

/* 节点ID的协议范围：CAN ID高6位承载节点地址，所以是0..63。
 * 配置表里允许出现的最小ID就是0；"空槽位"不用0表示，
 * 由MotorManager内部的已绑定标记区分。
 */
#define MOTOR_CONFIG_NODE_ID_MAX 63U

/* 单台电机的固定配置。 */
typedef struct
{
    uint8_t node_id;            /* 节点ID，范围0..63，全表唯一 */
    uint8_t bus_index;          /* CAN通道：0=FDCAN1，1=FDCAN2 */

    /* 减速比 = 电机轴转数 ÷ 输出轴转数（八台时也可能各不相同）。
     * 减速比为8表示：电机轴转8圈，输出轴转1圈。
     * 所以输出轴转数 = 电机轴转数 ÷ 减速比，是个越除越小的关系。
     * 必须有限且大于零，否则无法在电机轴与输出轴之间换算。
     */
    float   gear_ratio;

    /* 方向：只允许+1.0f或-1.0f。它定义输出轴的正方向，
     * 同时作用于目标换算和反馈换算，不能只反转发送指令。
     */
    float   direction;

    /* 位置目标边界，单位：度，相对该电机的软件零点。
     * 必须有限、min <= max，并且必须包含零点（min <= 0 <= max）。
     */
    float   min_angle_deg;
    float   max_angle_deg;

    /* 速度指令的绝对上限。单位沿用现有接口：电机轴转/秒。
     * 必须有限且大于零。超过上限的请求直接拒绝，不静默截断。
     */
    float   max_velocity_rev_s;
} MotorConfig;

/* 配置校验结果。前向兼容：新增错误类型一律加在MOTOR_CONFIG_ERR_COUNT之前。 */
typedef enum
{
    MOTOR_CONFIG_OK = 0,
    MOTOR_CONFIG_ERR_NULL,        /* 配置数组为空指针 */
    MOTOR_CONFIG_ERR_COUNT,       /* 数量不在1..MOTOR_CONFIG_MAX_NODES之间 */
    MOTOR_CONFIG_ERR_NODE_ID,     /* 节点ID超出协议范围 */
    MOTOR_CONFIG_ERR_NODE_DUP,    /* 节点ID重复，无法唯一定位电机 */
    MOTOR_CONFIG_ERR_BUS,         /* CAN通道下标越界 */
    MOTOR_CONFIG_ERR_GEAR,        /* 减速比不是有限正数 */
    MOTOR_CONFIG_ERR_DIRECTION,   /* 方向不是+1或-1 */
    MOTOR_CONFIG_ERR_ANGLE,       /* 角度限位非有限、顺序颠倒或不含零点 */
    MOTOR_CONFIG_ERR_VELOCITY,    /* 速度上限不是有限正数 */
    MOTOR_CONFIG_ERR_NODE_RESERVED, /* 节点ID落在保留给非电机设备的号段 */
    MOTOR_CONFIG_ERR_COUNT_       /* 哨兵，仅用于数组定长 */
} MotorConfig_Error;

/* 校验一张配置表，不访问任何硬件，不依赖内部全局表。
 * configs/count 为待校验的配置项及其个数。
 * 返回MOTOR_CONFIG_OK表示整表可用；否则返回第一个出错项的类型，
 * 并通过out_index（可为NULL）给出该项下标，供应用层打印诊断。
 * 本函数只做判断，不打印、不格式化、不改动传入的配置。
 *
 * 注意调用顺序：本函数必须先于任何"用bus_index索引CAN句柄"的代码执行，
 * 否则非法下标会越界访问句柄数组。
 */
MotorConfig_Error MotorConfig_Validate(const MotorConfig *configs,
                                       uint8_t count,
                                       uint8_t *out_index);

/* 默认STW表：节点1–3在FDCAN1、节点5–8在FDCAN2，减速比8、方向正向。
 * 节点1–3/5–7目标±45°，节点8目标±360°；速度上限3转/秒。
 * 2026-11-20从本表移除节点4，CAN1上的C610 ID4由M2006应用单独管理。
 * 角度限位同时是位置目标的拒绝边界和速度模式越限保护的触发阈值，
 * 改这一个值两处一起生效。
 *
 * 2026-09-21按现场给的节点号与总线分配从2条扩到8条。
 * 注意这次两台的**总线都变了**：节点8由FDCAN1改到FDCAN2、
 * 节点1由FDCAN2改到FDCAN1，接线要跟着改，否则已有的两台会直接显示离线。
 *
 * 表项不都代表已接的电机。没接的节点没有心跳、状态一直是离线，
 * 这是预期的；方向那几台也还没在真机上确认过，接上后要逐台核对。
 */
extern const MotorConfig g_motor_config[];

/* 默认配置表的条目数 */
/* 七台STW；M2006+C610 ID4由独立模块管理，不伪装成STW位置节点。 */
#define MOTOR_CONFIG_DEFAULT_COUNT 7U

#endif
