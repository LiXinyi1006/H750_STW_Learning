#include "stw_motor.h"
#include <string.h>
#include <math.h>

static HAL_StatusTypeDef SendCommand(FDCAN_HandleTypeDef *can, uint8_t node_id,
                                    uint8_t command, const uint8_t *data, uint8_t length)
{
    if (node_id > 63U) return HAL_ERROR;
    return BSP_CAN_Send(can, ((uint32_t)node_id << 5U) | command, data, length);
}

HAL_StatusTypeDef Motor_SetAxisState(FDCAN_HandleTypeDef *can, uint8_t node_id, uint32_t state)
{
    uint8_t data[4];
    /* STM32为小端，直接复制32位状态值到协议数据。 */
    memcpy(data, &state, sizeof(state));
    return SendCommand(can, node_id, STW_CMD_SET_AXIS_STATE, data, 4U);
}

HAL_StatusTypeDef Motor_SetVelocityMode(FDCAN_HandleTypeDef *can, uint8_t node_id)
{
    uint8_t data[8] = {0};
    uint32_t control_mode = 2U; /* 驱动器速度控制 */
    uint32_t input_mode = 1U;   /* 直接输入 */
    memcpy(data, &control_mode, sizeof(control_mode));
    memcpy(data + 4, &input_mode, sizeof(input_mode));
    return SendCommand(can, node_id, STW_CMD_SET_MODE, data, 8U);
}

HAL_StatusTypeDef Motor_SetVelocity(FDCAN_HandleTypeDef *can, uint8_t node_id, float velocity)
{
    if (!isfinite(velocity)) return HAL_ERROR;
    uint8_t data[8] = {0}; /* 后4字节保持零，即零力矩前馈 */
    memcpy(data, &velocity, sizeof(velocity));
    return SendCommand(can, node_id, STW_CMD_SET_VELOCITY, data, 8U);
}

/* 选择位置控制模式。
 * 驱动器内部完成位置闭环，STM32不需要在这里编写PID。
 */
HAL_StatusTypeDef Motor_SetPositionMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id)
{
    uint8_t data[8] = {0};

    uint32_t control_mode = 3U; /* 3：位置控制 */
    uint32_t input_mode = 5U;   /* 5：梯形轨迹输入 */

    /* 前4字节放控制模式，后4字节放输入模式。
     * STM32使用小端格式，与该协议要求一致。
     */
    memcpy(&data[0], &control_mode, sizeof(control_mode));
    memcpy(&data[4], &input_mode, sizeof(input_mode));

    return SendCommand(
        can, node_id, STW_CMD_SET_MODE, data, 8U);
}

/* 发送位置目标。
 * 注意：position_rev是电机轴绝对转数，不是输出轴角度。
 */
HAL_StatusTypeDef Motor_SetPosition(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev)
{
    /* 拒绝NaN或无穷大等无效数值 */
    if (!isfinite(position_rev))
    {
        return HAL_ERROR;
    }

    uint8_t data[8] = {0};

    /* 字节0~3：float类型的位置目标。
     * 字节4~5：int16类型的速度前馈，暂时为0。
     * 字节6~7：int16类型的力矩前馈，暂时为0。
     * 注意：后4字节不是一个float。
     */
    memcpy(&data[0], &position_rev, sizeof(position_rev));

    return SendCommand(
        can, node_id, STW_CMD_SET_POSITION, data, 8U);
}
/* 清除驱动器锁存的错误。
 * 进入闭环前必须先清，否则上次的错误会让驱动器拒绝新的状态请求。
 */
HAL_StatusTypeDef Motor_ClearErrors(FDCAN_HandleTypeDef *can, uint8_t node_id)
{
    return SendCommand(can, node_id, STW_CMD_CLEAR_ERRORS, NULL, 0U);
}

/* 只发送速度限制，不调用HAL_Delay */
HAL_StatusTypeDef Motor_SetTrajectoryVelocity(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float velocity)
{
    if (!isfinite(velocity) || velocity <= 0.0f)
    {
        return HAL_ERROR;
    }

    uint8_t data[4];
    memcpy(data, &velocity, sizeof(velocity));

    return SendCommand(
        can, node_id, STW_CMD_SET_TRAJ_VEL, data, 4U);
}

/* 只发送加减速度限制，不调用HAL_Delay */
HAL_StatusTypeDef Motor_SetTrajectoryAcceleration(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float accel,
    float decel)
{
    if (!isfinite(accel) || accel <= 0.0f ||
        !isfinite(decel) || decel <= 0.0f)
    {
        return HAL_ERROR;
    }

    uint8_t data[8];

    /* 前4字节为加速度，后4字节为减速度 */
    memcpy(&data[0], &accel, sizeof(accel));
    memcpy(&data[4], &decel, sizeof(decel));

    return SendCommand(
        can, node_id, STW_CMD_SET_TRAJ_ACCEL, data, 8U);
}

STW_RxResult Motor_ParseFrame(Motor_t *motor, const BSP_CAN_Frame *frame, uint32_t now)
{
    if (motor == NULL || frame == NULL || frame->id > 0x7FFU ||
        (frame->id >> 5U) != motor->node_id || frame->length != 8U)
        return STW_RX_IGNORED;

    switch (frame->id & 0x1FU)
    {
        case STW_CMD_HEARTBEAT:
            memcpy(&motor->axis_error, frame->data, sizeof(motor->axis_error));
            motor->axis_state = frame->data[4];
            motor->heartbeat_flags = frame->data[5];
            motor->heartbeat_tick = now;
            motor->heartbeat_valid = 1U;
            return STW_RX_HEARTBEAT;
        case STW_CMD_ENCODER_ESTIMATES:
            memcpy(&motor->position_rev, frame->data, sizeof(float));
            memcpy(&motor->velocity_rev_s, frame->data + 4, sizeof(float));
            motor->feedback_valid = 1U;
            motor->feedback_updated = 1U;
            motor->feedback_tick = now;
            return STW_RX_POSITION;
        default:
            return STW_RX_IGNORED;
    }
}
