#include "motor_config.h"
#include <math.h>

/* 默认配置表。
 *
 * 2026-09-21按现场给的分配从2条扩到8条：
 *   节点1–4 → FDCAN1(bus 0)，节点5–8 → FDCAN2(bus 1)
 *   减速比8.0，方向正向(+1)，位置目标±45°，速度上限3转/秒（就是原来
 *   motor_test.c里的TEST_SPEED_REV_S，单位仍是电机轴转/秒）。
 *
 * 角度限位±30°在2026-09-21按现场意见放宽到±45°。这个值同时是位置目标的
 * 检查边界和速度模式越限保护的触发阈值（见motor_manager.c的SpeedRunTripsLimit），
 * 两边共用同一处配置，不会各说各话。
 *
 * **这次两台的CAN总线互换了**：原来节点8在FDCAN1、节点1在FDCAN2，
 * 按新分配变成了节点1在FDCAN1、节点8在FDCAN2。接线不跟着改的话，
 * 现场已有的那两台会直接显示离线——这是本次最容易踩的一处。
 *
 * 表里这8条不都是已接的电机。没接的节点没有心跳、状态一直是离线，
 * 这是预期的；同理，它们的**方向全部按+1填写但没在真机上确认过**，
 * 左右腿镜像装配时很可能有一半要改成-1。接一台核一台。
 *
 * 为什么要预置没接的条目：GROUP要跨8台一次发目标，配置表缺条目就
 * 连不进"待发队列"，八台的代码路径没法在真机上走。代价是STATUS里会
 * 多出离线条目——判断依据是"从来没收到过心跳"，与"线断了"用同一套显示，
 * 区分不了，接线过程中要自己记住接了哪几台。
 *
 * 停止流程对"从上线到现在一次都没出现过的节点"不发帧（见
 * motor_manager.c的ProcessMotorStop）。没有这道保护的话，STOP ALL
 * 会给不存在的节点发IDLE，而AutoRetransmission开着，一帧大约32次
 * 重传就能把那条总线打进bus-off。
 */
const MotorConfig g_motor_config[MOTOR_CONFIG_DEFAULT_COUNT] = {
    /* ---- FDCAN1：节点1–4 ---- */
    {
        /* 节点1：现场已有的一台（原来在FDCAN2） */
        .node_id           = 1U,
        .bus_index         = 0U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点2：预留，未确认是否已接线 */
        .node_id           = 2U,
        .bus_index         = 0U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点3：预留，未确认是否已接线 */
        .node_id           = 3U,
        .bus_index         = 0U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点4：预留，未确认是否已接线 */
        .node_id           = 4U,
        .bus_index         = 0U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },

    /* ---- FDCAN2：节点5–8 ---- */
    {
        /* 节点5：预留，未确认是否已接线 */
        .node_id           = 5U,
        .bus_index         = 1U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点6：预留，未确认是否已接线 */
        .node_id           = 6U,
        .bus_index         = 1U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点7：预留，未确认是否已接线 */
        .node_id           = 7U,
        .bus_index         = 1U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点8：现场已有的一台（原来在FDCAN1） */
        .node_id           = 8U,
        .bus_index         = 1U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -45.0f,
        .max_angle_deg     = 45.0f,
        .max_velocity_rev_s = 3.0f
    }
};

/* 方向只接受+1或-1，别的值（含0、±0.5、NaN）都拒绝：
 * 0会把所有目标都压成零点，其它值则会静默改变角度与速度的含义。
 */
static uint8_t DirectionValid(float direction)
{
    return (direction == 1.0f || direction == -1.0f) ? 1U : 0U;
}

/* 角度限位必须有限、顺序正确，并且包含零点。
 * 不含零点意味着"回到零点"这个动作按配置是被禁止的，
 * 而0是软件零点复位后的默认目标，允许配置出这种自相矛盾的状态没有意义。
 */
static uint8_t AngleLimitsValid(float min_deg, float max_deg)
{
    if (!isfinite(min_deg) || !isfinite(max_deg)) return 0U;
    if (min_deg > max_deg) return 0U;
    if (min_deg > 0.0f || max_deg < 0.0f) return 0U;
    return 1U;
}

MotorConfig_Error MotorConfig_Validate(const MotorConfig *configs,
                                       uint8_t count,
                                       uint8_t *out_index)
{
    if (out_index != NULL) *out_index = 0U;

    if (configs == NULL) return MOTOR_CONFIG_ERR_NULL;

    /* 数量下限是1：空表没有可管理的电机，也不该被当成合法配置 */
    if (count == 0U || count > MOTOR_CONFIG_MAX_NODES)
    {
        return MOTOR_CONFIG_ERR_COUNT;
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        const MotorConfig *cfg = &configs[i];

        if (out_index != NULL) *out_index = i;

        /* 节点ID范围。超出范围时后面的寻址都会算错 */
        if (cfg->node_id > MOTOR_CONFIG_NODE_ID_MAX)
        {
            return MOTOR_CONFIG_ERR_NODE_ID;
        }

        /* 节点ID 0 整段（0x00~0x1F）已被非电机设备占用。
         *
         * DM-IMU-L1 沿用它自己的ID方案：从机ID默认0x10、主机ID默认0x11，
         * 而这两个值按本项目的编码 (节点号<<5)|命令 正好落在"节点0"的
         * 命令槽里。允许节点0，就等于允许总线上同时存在"电机0x11"和
         * "IMU的0x11"。
         *
         * 分发表是按ID匹配的，先登记的那个赢，另一路静默失效。
         * 这种错的表面现象只是"某台电机时好时坏"，在串口上
         * 和接触不良完全分不开——所以在配置阶段就挡掉，不留到现场。
         */
        if (cfg->node_id == 0U)
        {
            return MOTOR_CONFIG_ERR_NODE_RESERVED;
        }

        /* 节点ID必须全表唯一：否则一条按节点号的请求不知道发给谁，
         * 收帧时也无法判断该更新哪一条记录。
         */
        for (uint8_t j = 0U; j < i; j++)
        {
            if (configs[j].node_id == cfg->node_id)
            {
                return MOTOR_CONFIG_ERR_NODE_DUP;
            }
        }

        /* CAN通道必须能安全地索引句柄数组，越界会把别的内存当句柄用 */
        if (cfg->bus_index >= MOTOR_CONFIG_BUS_COUNT)
        {
            return MOTOR_CONFIG_ERR_BUS;
        }

        if (!isfinite(cfg->gear_ratio) || cfg->gear_ratio <= 0.0f)
        {
            return MOTOR_CONFIG_ERR_GEAR;
        }

        if (DirectionValid(cfg->direction) == 0U)
        {
            return MOTOR_CONFIG_ERR_DIRECTION;
        }

        if (AngleLimitsValid(cfg->min_angle_deg, cfg->max_angle_deg) == 0U)
        {
            return MOTOR_CONFIG_ERR_ANGLE;
        }

        if (!isfinite(cfg->max_velocity_rev_s) ||
            cfg->max_velocity_rev_s <= 0.0f)
        {
            return MOTOR_CONFIG_ERR_VELOCITY;
        }
    }

    /* 全部通过：不再指认任何出错项 */
    if (out_index != NULL) *out_index = 0U;

    return MOTOR_CONFIG_OK;
}
