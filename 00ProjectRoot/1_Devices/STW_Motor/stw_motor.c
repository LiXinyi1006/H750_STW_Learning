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

/* 设置控制模式。前4字节控制模式，后4字节输入模式。
 * 位置模式、速度模式、力矩模式都走这一条，只是两个字段不同。
 * STM32使用小端格式，与该协议要求一致。
 */
HAL_StatusTypeDef Motor_SetControllerMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    uint32_t control_mode,
    uint32_t input_mode)
{
    uint8_t data[8] = {0};

    memcpy(&data[0], &control_mode, sizeof(control_mode));
    memcpy(&data[4], &input_mode, sizeof(input_mode));

    return SendCommand(can, node_id, STW_CMD_SET_MODE, data, 8U);
}

HAL_StatusTypeDef Motor_SetVelocityMode(FDCAN_HandleTypeDef *can, uint8_t node_id)
{
    return Motor_SetControllerMode(can, node_id,
                                   STW_CONTROL_MODE_VELOCITY,
                                   STW_INPUT_MODE_PASSTHROUGH);
}

/* 选择位置控制模式。
 * 驱动器内部完成位置闭环，STM32不需要在这里编写PID。
 */
HAL_StatusTypeDef Motor_SetPositionMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id)
{
    return Motor_SetControllerMode(can, node_id,
                                   STW_CONTROL_MODE_POSITION,
                                   STW_INPUT_MODE_TRAPEZOIDAL);
}

/* 纯力矩模式：控制模式1（力矩）+ 输入模式1（直接输入）。
 * 进这个模式之前应当先用Motor_SetLimits压住电流上限，
 * 顺序反过来会留出一段没有限流的窗口。
 */
HAL_StatusTypeDef Motor_SetTorqueMode(FDCAN_HandleTypeDef *can, uint8_t node_id)
{
    return Motor_SetControllerMode(can, node_id,
                                   STW_CONTROL_MODE_TORQUE,
                                   STW_INPUT_MODE_PASSTHROUGH);
}

/* 力矩前馈字段的换算。
 * 0x0C里的Torque_FF是int16、单位0.001N·m，所以要乘1000再取整；
 * 范围±32.767N·m（电机额定5N·m、峰值11N·m都落在里面）。
 * 超出范围时**饱和而不是回绕**：回绕会把一个"给大一点"的意图
 * 变成反方向的力，这是这个换算里唯一真正危险的错法。
 */
static int16_t TorqueToMilliNm(float torque_nm)
{
    float milli = torque_nm * STW_TORQUE_FF_MILLI_NM;

    /* 先饱和再取整：放到取整之后做的话，32767.6 会先变成 32768，
     * 转 int16 就是未定义行为（真机上多半回绕成负数）。
     */
    if (milli >= (float)STW_TORQUE_FF_MAX_MILLI_NM)
    {
        return (int16_t)STW_TORQUE_FF_MAX_MILLI_NM;
    }
    if (milli <= -(float)STW_TORQUE_FF_MAX_MILLI_NM)
    {
        return (int16_t)(-STW_TORQUE_FF_MAX_MILLI_NM);
    }

    /* 加0.5/-0.5再截断就是四舍五入。直接强转是向零取整，
     * 会让小力矩被抹成0——而"第一次给小力矩看有没有反应"
     * 正是探针实验的第一步，抹成0等于整个实验没有信号。
     */
    return (int16_t)((milli >= 0.0f) ? (milli + 0.5f) : (milli - 0.5f));
}

/* 发送位置目标 + 力矩前馈。
 * 注意：position_rev是电机轴绝对转数，不是输出轴角度。
 * torque_nm为0时与只发位置目标等价。
 */
HAL_StatusTypeDef Motor_SetPositionWithTorqueFeedForward(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev,
    float torque_nm)
{
    /* 拒绝NaN或无穷大等无效数值 */
    if (!isfinite(position_rev) || !isfinite(torque_nm))
    {
        return HAL_ERROR;
    }

    uint8_t data[8] = {0};
    int16_t torque_milli_nm = TorqueToMilliNm(torque_nm);

    /* 字节0~3：float类型的位置目标。
     * 字节4~5：int16类型的速度前馈，保持0（梯形轨迹自己算速度）。
     * 字节6~7：int16类型的力矩前馈，单位0.001N·m。
     * 注意：后4字节不是一个float，是两个int16。
     */
    memcpy(&data[0], &position_rev, sizeof(position_rev));
    memcpy(&data[6], &torque_milli_nm, sizeof(torque_milli_nm));

    return SendCommand(
        can, node_id, STW_CMD_SET_POSITION, data, 8U);
}

/* 发送位置目标。力矩前馈给0，行为与加这个参数之前完全一致。 */
HAL_StatusTypeDef Motor_SetPosition(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev)
{
    return Motor_SetPositionWithTorqueFeedForward(
        can, node_id, position_rev, 0.0f);
}

/* 速度目标 + 力矩前馈。
 * 0x0D的后4字节是**float32**、单位N·m，和0x0C的int16不一样，
 * 两个命令的同一个概念用了两种编码，别照抄。
 */
HAL_StatusTypeDef Motor_SetVelocityWithTorqueFeedForward(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float velocity,
    float torque_nm)
{
    if (!isfinite(velocity) || !isfinite(torque_nm)) return HAL_ERROR;

    uint8_t data[8];
    memcpy(&data[0], &velocity, sizeof(velocity));
    memcpy(&data[4], &torque_nm, sizeof(torque_nm));

    return SendCommand(can, node_id, STW_CMD_SET_VELOCITY, data, 8U);
}

HAL_StatusTypeDef Motor_SetVelocity(FDCAN_HandleTypeDef *can, uint8_t node_id, float velocity)
{
    return Motor_SetVelocityWithTorqueFeedForward(can, node_id, velocity, 0.0f);
}

/* 直接给力矩目标。只发4字节——手册里0x0E的表格只列了offset 0一个字段。
 * 这个函数不检查当前是不是力矩模式：在位置/速度模式下它改的是
 * 同样的input_torque字段，效果是"变成前馈"，不会报错。
 * 门控（必须先切模式）在管理层，这里只负责编码正确。
 */
HAL_StatusTypeDef Motor_SetTorque(FDCAN_HandleTypeDef *can, uint8_t node_id, float torque_nm)
{
    if (!isfinite(torque_nm)) return HAL_ERROR;

    uint8_t data[4];
    memcpy(data, &torque_nm, sizeof(torque_nm));

    return SendCommand(can, node_id, STW_CMD_SET_INPUT_TORQUE, data, 4U);
}

/* 运行期限制：速度上限(rev/s) + 电流上限(A)。
 * 两个都是float32、必须都有效，缺一个就整帧不发——
 * 只填一个字段意味着另一个字段是0，那等于把电机限死，比不发更糟。
 */
HAL_StatusTypeDef Motor_SetLimits(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float vel_limit_rev_s,
    float current_lim_a)
{
    if (!isfinite(vel_limit_rev_s) || vel_limit_rev_s <= 0.0f ||
        !isfinite(current_lim_a) || current_lim_a <= 0.0f)
    {
        return HAL_ERROR;
    }

    uint8_t data[8];
    memcpy(&data[0], &vel_limit_rev_s, sizeof(vel_limit_rev_s));
    memcpy(&data[4], &current_lim_a, sizeof(current_lim_a));

    return SendCommand(can, node_id, STW_CMD_SET_LIMITS, data, 8U);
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

HAL_StatusTypeDef Motor_RequestDriveTorque(FDCAN_HandleTypeDef *can, uint8_t node_id)
{
    if (node_id > 63U) return HAL_ERROR;
    return BSP_CAN_RequestRemote(can, ((uint32_t)node_id << 5U) | STW_CMD_GET_TORQUES, 8U);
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
        case STW_CMD_GET_TORQUES:
        {
            float target_nm;
            float feedback_nm;
            memcpy(&target_nm, frame->data, sizeof(target_nm));
            memcpy(&feedback_nm, frame->data + 4U, sizeof(feedback_nm));
            if (!isfinite(target_nm) || !isfinite(feedback_nm)) return STW_RX_IGNORED;

            /* 力矩回应独立计时，不能让它给心跳或位置反馈续期。 */
            motor->drive_torque.setpoint_nm = target_nm;
            motor->drive_torque.feedback_nm = feedback_nm;
            motor->drive_torque.tick_ms = now;
            motor->drive_torque.sequence++;
            motor->drive_torque.valid = 1U;
            return STW_RX_TORQUE;
        }
        default:
            return STW_RX_IGNORED;
    }
}
