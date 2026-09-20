#include "motor_config.h"
#include <math.h>

/* 默认配置表。
 *
 * 与拆分前的行为完全一致：
 *   节点8 → FDCAN1(bus 0)，节点1 → FDCAN2(bus 1)
 *   减速比8.0，方向正向(+1)，位置目标±30°，速度上限3转/秒（就是原来
 *   motor_test.c里的TEST_SPEED_REV_S，单位仍是电机轴转/秒）。
 *
 * 不去预置另外六台电机的占位条目：没有接的电机不应该出现在配置表里，
 * 否则会被当成"已配置但离线"的节点，STATUS里多出一堆不存在的电机，
 * 操作者分不清是没接线还是线断了。要扩到八台时按现场接线补条目。
 */
const MotorConfig g_motor_config[MOTOR_CONFIG_DEFAULT_COUNT] = {
    {
        /* 节点8：FDCAN1 */
        .node_id           = 8U,
        .bus_index         = 0U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -30.0f,
        .max_angle_deg     = 30.0f,
        .max_velocity_rev_s = 3.0f
    },
    {
        /* 节点1：FDCAN2 */
        .node_id           = 1U,
        .bus_index         = 1U,
        .gear_ratio        = 8.0f,
        .direction         = 1.0f,
        .min_angle_deg     = -30.0f,
        .max_angle_deg     = 30.0f,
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
