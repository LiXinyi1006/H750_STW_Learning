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
#define STW_CMD_GET_TORQUES        0x1CU
#define STW_STATE_IDLE             1U
#define STW_STATE_CLOSED_LOOP      8U
/* 设置位置目标，位置单位为电机轴转数 */
#define STW_CMD_SET_POSITION      0x0CU

/* 梯形轨迹的速度和加减速度限制 */
#define STW_CMD_SET_TRAJ_VEL       0x11U
#define STW_CMD_SET_TRAJ_ACCEL     0x12U

/* 力矩前馈/力矩目标。0x0E只有4字节，这是手册里唯一
 * 只有一个字段的Set系列命令（其余大都带一个第二字段）。
 * 单位是**N·m**，float32；手册没说这个力矩算电机轴还是输出轴，
 * 配置表里的gear_ratio是电机轴的，所以两者差8倍——
 * 这一条没有验证过，用之前必须台架标定。
 */
#define STW_CMD_SET_INPUT_TORQUE   0x0EU

/* 运行期限制：速度上限(rev/s) + 电流上限(A)。
 * 力矩模式下速度上限**只有在驱动器侧把enable_torque_mode_vel_limit
 * 配成1之后才生效**，那是个配置项，CAN下不去。
 * 所以这里设的值在位置/速度模式下可靠，在力矩模式下不保证。
 */
#define STW_CMD_SET_LIMITS         0x0FU

/* 控制模式取值（0x0B的第一个字段） */
#define STW_CONTROL_MODE_TORQUE    1U
#define STW_CONTROL_MODE_VELOCITY  2U
#define STW_CONTROL_MODE_POSITION  3U

/* 输入模式取值（0x0B的第二个字段） */
#define STW_INPUT_MODE_PASSTHROUGH 1U  /* 直接输入 */
#define STW_INPUT_MODE_TRAPEZOIDAL 5U  /* 位置+梯形轨迹 */

/* 0x0C / 0x0D 里力矩前馈字段的换算：0x0C是int16、单位0.001N·m，
 * 0x0D是float32、单位N·m。两个命令的单位不一样，不要混。
 */
#define STW_TORQUE_FF_MILLI_NM     1000.0f
#define STW_TORQUE_FF_MAX_NM       32.767f  /* 手册给的量程上界 */
#define STW_TORQUE_FF_MAX_MILLI_NM  32767   /* 同一上界，换算后的整数形式 */

/* SIMPLE 0x1C 两个字段均以N·m报告。保留驱动器原始符号与量级，
 * 输出轴/转子侧归属需实机核实，不能乘减速比当成外部关节力矩。 */
typedef struct
{
    float setpoint_nm;
    float feedback_nm;
    uint32_t tick_ms;
    uint32_t sequence;
    uint8_t valid;
} STW_TorqueFeedback;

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
    STW_TorqueFeedback drive_torque;
} Motor_t;

typedef enum
{
    STW_RX_IGNORED = 0,
    STW_RX_HEARTBEAT,
    STW_RX_POSITION,
    STW_RX_TORQUE
} STW_RxResult;

HAL_StatusTypeDef Motor_SetAxisState(FDCAN_HandleTypeDef *can, uint8_t node_id, uint32_t state);
HAL_StatusTypeDef Motor_SetVelocityMode(FDCAN_HandleTypeDef *can, uint8_t node_id);
HAL_StatusTypeDef Motor_SetVelocity(FDCAN_HandleTypeDef *can, uint8_t node_id, float velocity);
/* 选择驱动器自带的位置控制和梯形轨迹模式 */
HAL_StatusTypeDef Motor_SetPositionMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id);

/* 发送电机轴的绝对位置目标，单位：转 */
HAL_StatusTypeDef Motor_SetPosition(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev);

/* ------------------------------------------------------------------
 * 力矩相关
 *
 * 三条路，按风险从低到高：
 *   1) 位置/速度命令上的**力矩前馈**（0x0C/0x0D的后4字节）——
 *      驱动器自己的位置环还在管着关节，前馈只是"多推一把"，
 *      最坏结果是位置被顶偏，不会持续出力。**先用这条量符号和量级。**
 *   2) 纯力矩模式（0x0B控制模式=1 + 0x0E）—— 驱动器不再管位置。
 *      参数错误、链路中断、STM32挂死都会变成"一直推"，
 *      没有任何一层会自动收手。**手边必须有能按下去的东西。**
 *   3) MIT模式（0x0B控制模式=3 + 输入模式=9）—— 未实现，那是把位置环
 *      搬到STM32上的事，见交付说明25.6。
 *
 * 下面这些函数都只发一帧、不等待、不做状态判断；门控在管理层。
 * ------------------------------------------------------------------ */

/* 位置目标 + 力矩前馈。torque_nm为0时与Motor_SetPosition完全等价。
 * 前馈给驱动器**叠加**在位置环输出之上，不是替代它。
 */
HAL_StatusTypeDef Motor_SetPositionWithTorqueFeedForward(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float position_rev,
    float torque_nm);

/* 速度目标 + 力矩前馈（0x0D的后4字节是float32，单位N·m）。 */
HAL_StatusTypeDef Motor_SetVelocityWithTorqueFeedForward(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float velocity,
    float torque_nm);

/* 只切换控制模式，不碰目标值。control_mode/input_mode取值见上面的宏。
 * 速度模式和位置模式两个老函数是它的特例。
 */
HAL_StatusTypeDef Motor_SetControllerMode(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    uint32_t control_mode,
    uint32_t input_mode);

/* 纯力矩模式：control_mode=1 + input_mode=1 */
HAL_StatusTypeDef Motor_SetTorqueMode(FDCAN_HandleTypeDef *can, uint8_t node_id);

/* 直接给力矩目标，单位N·m。**调用前必须已经在力矩模式下**，
 * 否则这帧改的是input_torque（位置/速度模式下的前馈字段），
 * 会让关节突然多出一股力。
 */
HAL_StatusTypeDef Motor_SetTorque(FDCAN_HandleTypeDef *can, uint8_t node_id, float torque_nm);

/* 运行期限制。力矩模式下速度上限是否生效取决于驱动器侧配置（见上面的宏）。 */
HAL_StatusTypeDef Motor_SetLimits(
    FDCAN_HandleTypeDef *can,
    uint8_t node_id,
    float vel_limit_rev_s,
    float current_lim_a);

STW_RxResult Motor_ParseFrame(Motor_t *motor, const BSP_CAN_Frame *frame, uint32_t now);
/* 只发Get_Torques远程请求，由同一CAN接收入口读取响应。 */
HAL_StatusTypeDef Motor_RequestDriveTorque(FDCAN_HandleTypeDef *can, uint8_t node_id);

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
