#ifndef STW_MOTOR_H
#define STW_MOTOR_H

#include "bsp_can.h"

/* 设备层只处理STW协议和电机数据，不依赖串口、LED或测试按键。
 * CAN Simple反馈为电机轴rev/rev/s；不可当作MIT的输出轴rad/rad/s。
 * 应用层持有电机记录，未来八个节点各自使用一份，避免全局状态混用。 */
#define STW_CMD_HEARTBEAT          0x01U
#define STW_CMD_SET_AXIS_STATE     0x07U
#define STW_CMD_ENCODER_ESTIMATES  0x09U
#define STW_CMD_SET_MODE           0x0BU
#define STW_CMD_SET_VELOCITY       0x0DU
#define STW_CMD_CLEAR_ERRORS       0x18U
#define STW_STATE_IDLE             1U
#define STW_STATE_CLOSED_LOOP      8U
/* 设置位置目标，位置单位为电机轴转数 */
#define STW_CMD_SET_POSITION      0x0CU

/* 梯形轨迹的速度和加减速度限制 */
#define STW_CMD_SET_TRAJ_VEL       0x11U
#define STW_CMD_SET_TRAJ_ACCEL     0x12U


typedef struct
{
    uint8_t node_id;
    float position_rev;       /* 电机轴累计转数 */
    float velocity_rev_s;     /* 电机轴转/秒 */
    float zero_position_rev;  /* 软件零点，复位后丢失 */
    uint8_t run_requested;    /* 软件启动请求，与实际axis_state区分 */
    uint8_t feedback_updated;
    uint8_t feedback_valid;
    uint8_t zero_valid;
    uint32_t feedback_tick;
    uint32_t axis_error;      /* 心跳反馈的实际错误值 */
    uint8_t axis_state;       /* 心跳反馈的实际状态 */
    uint8_t heartbeat_flags;
    uint8_t heartbeat_valid;
    uint32_t heartbeat_tick;
} Motor_t;

typedef enum
{
    STW_RX_IGNORED = 0,
    STW_RX_HEARTBEAT,
    STW_RX_POSITION
} STW_RxResult;

HAL_StatusTypeDef Motor_SetAxisState(FDCAN_HandleTypeDef *can, uint8_t node_id, uint32_t state);
HAL_StatusTypeDef Motor_SetVelocityMode(FDCAN_HandleTypeDef *can, uint8_t node_id);
HAL_StatusTypeDef Motor_SetVelocity(FDCAN_HandleTypeDef *can, uint8_t node_id, float velocity);
/* 暂时保留已验证的阻塞启停流程；多电机调度阶段再改为非阻塞状态机。
 * 返回值表示发送入队结果，不能代替心跳确认。 */
HAL_StatusTypeDef Motor_Start(FDCAN_HandleTypeDef *can, Motor_t *motor, float velocity);
/* 选择驱动器自带的位置控制和梯形轨迹模式 */
HAL_StatusTypeDef Motor_SetPositionMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id);

/* 发送电机轴的绝对位置目标，单位：转 */
HAL_StatusTypeDef Motor_SetPosition(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev);

/* 设置位置运动的轨迹限制。
 * 单位均以电机轴为准：
 * velocity：转/秒；accel、decel：转/秒²。
 */
HAL_StatusTypeDef Motor_SetTrajectoryLimits(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float velocity,
    float accel,
    float decel);

HAL_StatusTypeDef Motor_Stop(FDCAN_HandleTypeDef *can, Motor_t *motor);
STW_RxResult Motor_ParseFrame(Motor_t *motor, const BSP_CAN_Frame *frame, uint32_t now);

/* 以下接口每次只发送一帧，不主动等待。
 * 帧与帧之间的时序由应用层负责。
 */

/* 清除驱动器锁存的错误 */
HAL_StatusTypeDef Motor_ClearErrors(FDCAN_HandleTypeDef *can, uint8_t node_id);

/* 轨迹速度上限，单位：电机轴转/秒 */
HAL_StatusTypeDef Motor_SetTrajectoryVelocity(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float velocity);

/* 加减速度上限，单位：电机轴转/秒² */
HAL_StatusTypeDef Motor_SetTrajectoryAcceleration(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float accel,
    float decel);


#endif
