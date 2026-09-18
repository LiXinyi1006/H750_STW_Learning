#include "motor_test.h"
#include "stw_motor.h"
#include "bsp_uart.h" /* 串口字节由板级中断缓冲区提供 */
#include "main.h" /* 应用决定LED提示，设备驱动不依赖板载LED */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h> /* strtol、strtof：把文字转换为数字 */
#include <ctype.h>  /* isspace：判断空格和换行等字符 */
#include <errno.h>  /* 检查数字转换是否超出范围 */

#define DEFAULT_NODE_ID       8U
#define TEST_SPEED_REV_S      3.0f
#define HEARTBEAT_TIMEOUT_MS  1000U
#define FEEDBACK_TIMEOUT_MS   500U
#define PRINT_PERIOD_MS       1000U

/* 两条CAN总线：数组下标0对应FDCAN1，下标1对应FDCAN2 */
#define CAN_BUS_COUNT 2U

/* 串口指令只给出节点号、不指定总线时使用。
 * 节点号在两条总线上保持全局唯一，所以仍能唯一定位到一台电机。
 */
#define ANY_BUS_INDEX 0xFFU

typedef struct
{
    uint8_t node_id;
    float gear_ratio;
    uint8_t bus_index; /* 电机属于哪条CAN总线 */
} MotorConfig;

/* bus_index必须小于CAN_BUS_COUNT，它是can_buses[]的下标。 */
static const MotorConfig motor_config[] = {
    {8U, 8.0f, 0U}, /* 节点8：FDCAN1 */
    {1U, 8.0f, 1U}  /* 节点1：FDCAN2 */
};
#define MOTOR_COUNT (sizeof(motor_config) / sizeof(motor_config[0]))

/* 这是STM32的软件任务步骤，不是电机心跳中的axis_state。
 * 每次主循环只执行当前到期的一步，然后立即返回。
 */
typedef enum
{
    POS_START_NONE = 0,       /* 没有启动任务 */
    POS_START_VELOCITY,       /* 发送轨迹速度限制 */
    POS_START_ACCELERATION,   /* 发送轨迹加减速度限制 */
    POS_START_MODE,           /* 发送位置模式设置 */
    POS_START_TARGET,         /* 发送当前位置作为初始目标 */
    POS_START_CLOSED_LOOP,    /* 请求进入闭环 */
    POS_START_WAIT_HEARTBEAT  /* 等待心跳确认闭环成功 */
} PositionStartStep;

/* 速度模式启动步骤。帧的顺序与原来的阻塞版Motor_Start一致，
 * 只是把HAL_Delay换成主循环按20ms逐步推进。
 * 与位置启动互斥：任一时刻只有一条流程处于非NONE状态。
 */
typedef enum
{
    SPEED_START_NONE = 0,        /* 没有速度启动任务 */
    SPEED_START_CLEAR_ERRORS,    /* 清除驱动器锁存的错误 */
    SPEED_START_IDLE,            /* 先回到IDLE */
    SPEED_START_MODE,            /* 切换到速度模式 */
    SPEED_START_ZERO,            /* 速度给0，不沿用驱动器里的旧值 */
    SPEED_START_CLOSED_LOOP,     /* 请求进入闭环 */
    SPEED_START_WAIT_HEARTBEAT,  /* 等新心跳确认闭环 */
    SPEED_START_SET_VELOCITY     /* 确认闭环后再给目标速度 */
} SpeedStartStep;

/* 软件停止任务步骤，不是驱动器axis_state */
typedef enum
{
    MOTOR_STOP_NONE = 0,
    MOTOR_STOP_SEND,       /* 尝试发送IDLE */
    MOTOR_STOP_DRAIN,      /* 等待发送队列排空 */
    MOTOR_STOP_CONFIRM,    /* 等待新的IDLE心跳 */
    MOTOR_STOP_FAILED      /* 未确认成功，禁止重新启动 */
} MotorStopStep;

typedef struct
{
    Motor_t motor;
    float gear_ratio;
    uint8_t position_requested;
    uint8_t bus_index; /* 本电机所在总线，收帧时用它校验来源 */

    /* 指向本电机使用的CAN控制器，所有发送都使用它 */
    FDCAN_HandleTypeDef *can;
        /* 每台电机独立记录启动进度，两台可交替推进 */
    PositionStartStep start_step;

    /* 最近一次步骤切换的时间，单位ms */
    uint32_t start_step_tick;

    /* 闭环请求发送前的心跳时间，用于区分旧反馈 */
    uint32_t start_heartbeat_tick;

    /* 启动时捕获的保持位置，单位：电机轴转数 */
    float start_hold_rev;

    /* 速度启动任务，与位置启动互斥 */
    SpeedStartStep speed_step;
    uint32_t speed_step_tick;      /* 最近一次步骤切换的时间，单位ms */
    uint32_t speed_heartbeat_tick; /* 闭环请求前的心跳时间，用于区分旧反馈 */
    float speed_target_rev_s;      /* 闭环确认后再发送的目标速度 */

        MotorStopStep stop_step;
    uint32_t stop_begin_tick;     /* 整个停止任务开始时间 */
    uint32_t stop_attempt_tick;   /* 上次发送尝试时间 */
    uint32_t stop_heartbeat_tick; /* 用于识别新的心跳 */

} MotorSlot;

static MotorSlot motors[MOTOR_COUNT];
/* 保存两条总线，用于初始化和轮流接收 */
static FDCAN_HandleTypeDef *can_buses[CAN_BUS_COUNT];

/* 诊断计数：用来区分“总线上根本没有帧”和“有帧但节点号对不上”。
 * 这两种情况在STATE输出里都表现为OFFLINE，只有这里能分开。
 */
static uint32_t bus_rx_count[CAN_BUS_COUNT];
static uint32_t bus_rx_dropped[CAN_BUS_COUNT];
static uint32_t bus_last_unknown_id[CAN_BUS_COUNT];

static UART_HandleTypeDef *test_uart;
static uint32_t print_tick;
static size_t print_index;
/* 串口逐字节到达，先存满一行，再解释指令 */
static char uart_line[64];
static uint8_t uart_line_length = 0U;

/* 指令过长时，丢弃整行，避免执行被截断的命令 */
static uint8_t uart_line_overflow = 0U;

/* 板级缓冲区溢出，本行已经有字节丢失，同样必须丢弃整行：
 * 否则"POS 8 15"被截断成"POS 8 1"后仍是一条合法指令，会被照常执行。
 */
static uint8_t uart_line_lost = 0U;
static void UART_Print(const char *text)
{
    HAL_UART_Transmit(test_uart, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}


/* 查找失败返回NULL，绝不能把未知ID默认为第一台电机。
 * bus_index传入ANY_BUS_INDEX时只比节点号（串口指令）；
 * 传入具体总线时要求两者同时匹配，避免另一条总线上的同号节点覆盖本机记录。
 */
static MotorSlot *FindMotor(uint8_t node_id, uint8_t bus_index)
{
    for (size_t i = 0U; i < MOTOR_COUNT; i++)
    {
        if (motors[i].motor.node_id != node_id) continue;
        if (bus_index != ANY_BUS_INDEX &&
            motors[i].bus_index != bus_index) continue;
        return &motors[i];
    }
    return NULL;
}

/* 指令回复加节点前缀，便于区分是哪台电机的结果。 */
static void Motor_Print(const MotorSlot *slot, const char *message)
{
    char text[160];
    snprintf(text, sizeof(text), "ID=%u %s",
             (unsigned int)slot->motor.node_id, message);
    UART_Print(text);
}

static uint8_t MotorOnline(const Motor_t *motor, uint32_t now)
{
    return motor->heartbeat_valid != 0U &&
           (uint32_t)(now - motor->heartbeat_tick) <= HEARTBEAT_TIMEOUT_MS;
}

/* 位置模式首次启动：先把目标设为当前位置，再请求闭环。
 * 这样可以避免沿用驱动器中残留的旧目标。
 */
/* P指令只检查条件并登记任务，不在这里连续发送和等待。 */
static void StartPositionHold(MotorSlot *slot)
{
    uint32_t now = HAL_GetTick();

    if (slot->start_step != POS_START_NONE ||
        slot->motor.run_requested != 0U)
    {
        Motor_Print(slot, "SEND X BEFORE P\r\n");
        return;
    }

    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_state != STW_STATE_IDLE ||
        slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "NEED FRESH IDLE HEARTBEAT\r\n");
        return;
    }

    if (slot->motor.feedback_valid == 0U ||
        (uint32_t)(now - slot->motor.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
        !isfinite(slot->motor.position_rev) ||
        !isfinite(slot->motor.velocity_rev_s))
    {
        Motor_Print(slot, "NO FRESH POSITION\r\n");
        return;
    }

    if (fabsf(slot->motor.velocity_rev_s) > 0.02f)
    {
        Motor_Print(slot, "WAIT MOTOR STOP\r\n");
        return;
    }

    slot->start_hold_rev = slot->motor.position_rev;
    slot->start_step = POS_START_VELOCITY;
    slot->start_step_tick = now;

    /* 从登记任务起就占用运行流程，禁止中途置零或切速度模式。
     * 这些是请求标记，不代表驱动器已经进入闭环。
     */
    slot->motor.run_requested = 1U;
    slot->position_requested = 1U;

    Motor_Print(slot, "POSITION START SCHEDULED\r\n");
}

/* 将输出轴目标角度换算成电机轴转数，再交给驱动器执行。
 * 本阶段只允许软件零点附近±30°，方便小范围验证。
 */
/* 只检查并换算目标，不发送CAN，不让电机运动。
 * 返回1：检查通过，并通过target_rev输出电机轴目标转数。
 * 返回0：检查失败，已经输出具体原因。
 */
static uint8_t PrepareAngleTarget(
    MotorSlot *slot,
    float angle_deg,
    float *target_rev)
{
    uint32_t now = HAL_GetTick();

    if (slot == NULL || target_rev == NULL)
    {
        return 0U;
    }
        /* POS和GROUP也不能绕过停止任务的限制 */
    if (slot->stop_step != MOTOR_STOP_NONE)
    {
        Motor_Print(slot, "STOP NOT CONFIRMED\r\n");
        return 0U;
    }


        /* 必须等启动流程确认闭环后，才能发送POS或GROUP目标 */
    if (slot->start_step != POS_START_NONE)
    {
        Motor_Print(slot, "POSITION STARTING: WAIT READY\r\n");
        return 0U;
    }

    if (slot->motor.zero_valid == 0U)
    {
        Motor_Print(slot, "SET ZERO FIRST: X THEN Z\r\n");
        return 0U;
    }

    if (slot->position_requested == 0U ||
        slot->motor.run_requested == 0U)
    {
        Motor_Print(slot, "SEND P FIRST\r\n");
        return 0U;
    }

    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_state != STW_STATE_CLOSED_LOOP ||
        slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "POSITION CONTROL NOT READY\r\n");
        return 0U;
    }

    if (slot->motor.feedback_valid == 0U ||
        (uint32_t)(now - slot->motor.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
        !isfinite(slot->motor.position_rev))
    {
        Motor_Print(slot, "NO FRESH POSITION\r\n");
        return 0U;
    }

    if (!isfinite(angle_deg) || fabsf(angle_deg) > 30.0f)
    {
        Motor_Print(slot, "TARGET OUT OF TEST RANGE\r\n");
        return 0U;
    }

    /* 零点和减速比也必须有效，才能进行单位换算 */
    if (!isfinite(slot->motor.zero_position_rev) ||
        !isfinite(slot->gear_ratio) || slot->gear_ratio <= 0.0f)
    {
        Motor_Print(slot, "INVALID MOTOR CONFIG\r\n");
        return 0U;
    }

    /* 通过指针，把计算结果写入调用者提供的变量 */
    *target_rev = slot->motor.zero_position_rev
                + angle_deg * slot->gear_ratio / 360.0f;

    if (!isfinite(*target_rev))
    {
        Motor_Print(slot, "INVALID POSITION TARGET\r\n");
        return 0U;
    }

    return 1U;
}

/* 先取消后续启动步骤，再请求退出闭环。
 * 已经进入CAN队列的帧不会因修改start_step而自动撤回。
 */
/* X只登记停止任务，并立即取消尚未完成的启动。
 * 重复X不会不断延长当前任务的超时时间。
 */
static void RequestMotorIdle(MotorSlot *slot)
{
    /* 位置和速度两条启动流程都要立即取消：
     * 不取消的话，已经登记的步骤会在IDLE之后继续把电机重新开起来。
     */
    slot->start_step = POS_START_NONE;
    slot->speed_step = SPEED_START_NONE;

    if (slot->stop_step != MOTOR_STOP_NONE &&
        slot->stop_step != MOTOR_STOP_FAILED)
    {
        Motor_Print(slot, "STOP ALREADY PENDING\r\n");
        return;
    }

    /* 在确认退出闭环前，保持运行流程被占用 */
    slot->motor.run_requested = 1U;

    slot->stop_step = MOTOR_STOP_SEND;
    slot->stop_begin_tick = HAL_GetTick();

    /* 让主循环第一次检查时可以立即尝试发送 */
    slot->stop_attempt_tick = slot->stop_begin_tick - 20U;

    Motor_Print(slot, "STOP SCHEDULED\r\n");
}

/* 停止任务不使用HAL_Delay，由主循环反复调用 */
static void ProcessMotorStop(MotorSlot *slot)
{
    if (slot->stop_step == MOTOR_STOP_NONE ||
        slot->stop_step == MOTOR_STOP_FAILED)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 整个任务最多等待2秒，超时不冒充成功 */
    if ((uint32_t)(now - slot->stop_begin_tick) >= 2000U)
    {
        slot->stop_step = MOTOR_STOP_FAILED;
        Motor_Print(slot, "STOP UNCONFIRMED: CHECK CAN, RETRY X\r\n");
        return;
    }

    switch (slot->stop_step)
    {
        case MOTOR_STOP_SEND:
            /* 入队失败时每20ms重试，期间仍然处理串口和反馈 */
            if ((uint32_t)(now - slot->stop_attempt_tick) < 20U)
            {
                return;
            }

            slot->stop_attempt_tick = now;

            if (Motor_SetAxisState(
                    slot->can, slot->motor.node_id,
                    STW_STATE_IDLE) == HAL_OK)
            {
                slot->stop_step = MOTOR_STOP_DRAIN;
                Motor_Print(slot, "IDLE ENQUEUED\r\n");
            }
            break;

        case MOTOR_STOP_DRAIN:
            /* 取消软件启动任务不能撤回已经入队的闭环请求。
             * 当前使用FIFO模式，IDLE排在此前命令之后。
             * 先等队列排空，再观察后续的新心跳。
             */
            if (HAL_FDCAN_GetTxFifoFreeLevel(slot->can) ==
                slot->can->Init.TxFifoQueueElmtsNbr)
            {
                slot->stop_heartbeat_tick =
                    slot->motor.heartbeat_tick;
                slot->stop_step = MOTOR_STOP_CONFIRM;
            }
            break;

        case MOTOR_STOP_CONFIRM:
            /* 队列排空仍不等于对方执行成功，必须等新反馈 */
            if (MotorOnline(&slot->motor, now) &&
                slot->motor.heartbeat_tick !=
                    slot->stop_heartbeat_tick &&
                slot->motor.axis_state == STW_STATE_IDLE)
            {
                slot->motor.run_requested = 0U;
                slot->position_requested = 0U;
                slot->stop_step = MOTOR_STOP_NONE;

                Motor_Print(slot, "IDLE CONFIRMED\r\n");
            }
            break;

        default:
            slot->stop_step = MOTOR_STOP_FAILED;
            Motor_Print(slot, "STOP INVALID STEP\r\n");
            break;
    }
}


/* 每次调用最多推进一个步骤，不使用HAL_Delay。 */
static void ProcessPositionStart(MotorSlot *slot)
{
    if (slot->start_step == POS_START_NONE)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 启动期间失联或出现轴错误，取消任务并尝试退出闭环 */
    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "START ABORTED: HEARTBEAT OR ERROR\r\n");
        RequestMotorIdle(slot);
        return;
    }

    /* 闭环请求发出后，等待新心跳确认，而非只看发送返回值 */
    if (slot->start_step == POS_START_WAIT_HEARTBEAT)
    {
        if (slot->motor.heartbeat_tick != slot->start_heartbeat_tick &&
            slot->motor.axis_state == STW_STATE_CLOSED_LOOP)
        {
            slot->start_step = POS_START_NONE;
            Motor_Print(slot, "POSITION READY\r\n");
        }
        else if ((uint32_t)(now - slot->start_step_tick) >= 1500U)
        {
            Motor_Print(slot, "START TIMEOUT\r\n");
            RequestMotorIdle(slot);
        }

        return;
    }

    /* 进入闭环之前，驱动器应当保持IDLE */
    if (slot->motor.axis_state != STW_STATE_IDLE)
    {
        Motor_Print(slot, "START ABORTED: NOT IDLE\r\n");
        RequestMotorIdle(slot);
        return;
    }

    /* 时间未到就返回，主循环仍能接收串口和CAN反馈 */
    if ((uint32_t)(now - slot->start_step_tick) < 20U)
    {
        return;
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    PositionStartStep next_step = POS_START_NONE;

    switch (slot->start_step)
    {
        case POS_START_VELOCITY:
            status = Motor_SetTrajectoryVelocity(
                slot->can, slot->motor.node_id, 0.5f);
            next_step = POS_START_ACCELERATION;
            break;

        case POS_START_ACCELERATION:
            status = Motor_SetTrajectoryAcceleration(
                slot->can, slot->motor.node_id, 1.0f, 1.0f);
            next_step = POS_START_MODE;
            break;

        case POS_START_MODE:
            status = Motor_SetPositionMode(
                slot->can, slot->motor.node_id);
            next_step = POS_START_TARGET;
            break;

        case POS_START_TARGET:
            /* 写初始目标时重新捕获近期位置，避免使用过旧位置 */
            if (slot->motor.feedback_valid == 0U ||
                (uint32_t)(now - slot->motor.feedback_tick) >
                    FEEDBACK_TIMEOUT_MS ||
                !isfinite(slot->motor.position_rev) ||
                !isfinite(slot->motor.velocity_rev_s) ||
                fabsf(slot->motor.velocity_rev_s) > 0.02f)
            {
                Motor_Print(slot, "START ABORTED: POSITION NOT STABLE\r\n");
                RequestMotorIdle(slot);
                return;
            }

            slot->start_hold_rev = slot->motor.position_rev;
            status = Motor_SetPosition(
                slot->can, slot->motor.node_id,
                slot->start_hold_rev);
            next_step = POS_START_CLOSED_LOOP;
            break;

        case POS_START_CLOSED_LOOP:
            /* 保存此前的心跳时间，后面必须等新的心跳 */
            slot->start_heartbeat_tick = slot->motor.heartbeat_tick;
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id,
                STW_STATE_CLOSED_LOOP);
            next_step = POS_START_WAIT_HEARTBEAT;
            break;

        default:
            Motor_Print(slot, "START ABORTED: INVALID STEP\r\n");
            RequestMotorIdle(slot);
            return;
    }

    if (status != HAL_OK)
    {
        Motor_Print(slot, "START TX FAIL\r\n");
        RequestMotorIdle(slot);
        return;
    }

    /* 本步成功入队，记录下一步及开始等待的时间 */
    slot->start_step = next_step;
    slot->start_step_tick = HAL_GetTick();
}

/* S/R只登记速度启动任务，不在这里连续发送和等待。 */
static void StartSpeedRun(MotorSlot *slot, float velocity)
{
    /* 位置模式下必须先X退出，速度模式才能接管 */
    if (slot->position_requested != 0U)
    {
        Motor_Print(slot, "SEND X BEFORE S/R\r\n");
        return;
    }

    /* 位置或速度启动还没走完时，不允许插入新的启动任务 */
    if (slot->start_step != POS_START_NONE ||
        slot->speed_step != SPEED_START_NONE)
    {
        Motor_Print(slot, "START PENDING: WAIT READY\r\n");
        return;
    }

    /* 有锁存错误时直接给速度不会被执行，先X回到IDLE再重来 */
    if (slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "AXIS ERROR: SEND X FIRST\r\n");
        return;
    }

    /* 已经在速度模式运行：只更新速度，不重走整段启动流程 */
    if (slot->motor.run_requested != 0U)
    {
        if (Motor_SetVelocity(slot->can, slot->motor.node_id,
                              velocity) == HAL_OK)
            Motor_Print(slot, "MOTOR SPEED UPDATED\r\n");
        else
            Motor_Print(slot, "MOTOR TX FAIL\r\n");
        return;
    }

    slot->speed_target_rev_s = velocity;
    slot->speed_step = SPEED_START_CLEAR_ERRORS;
    slot->speed_step_tick = HAL_GetTick();

    /* 和位置启动一样，登记时就占用运行流程：
     * 期间禁止置零或切位置模式，直到确认退出闭环。
     */
    slot->motor.run_requested = 1U;

    Motor_Print(slot, "SPEED START SCHEDULED\r\n");
}

/* 每次调用最多推进一步，不使用HAL_Delay。
 * 等待闭环确认期间主循环照常处理串口和CAN反馈。
 */
static void ProcessSpeedStart(MotorSlot *slot)
{
    if (slot->speed_step == SPEED_START_NONE)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* 启动期间失联或出现轴错误，取消任务并尝试退出闭环 */
    if (!MotorOnline(&slot->motor, now) ||
        slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "SPEED START ABORTED: HEARTBEAT OR ERROR\r\n");
        RequestMotorIdle(slot);
        return;
    }

    /* 闭环请求发出后等待新心跳确认，而非只看发送返回值 */
    if (slot->speed_step == SPEED_START_WAIT_HEARTBEAT)
    {
        if (slot->motor.heartbeat_tick != slot->speed_heartbeat_tick &&
            slot->motor.axis_state == STW_STATE_CLOSED_LOOP)
        {
            slot->speed_step = SPEED_START_SET_VELOCITY;
            slot->speed_step_tick = now;
        }
        else if ((uint32_t)(now - slot->speed_step_tick) >= 1500U)
        {
            Motor_Print(slot, "SPEED START TIMEOUT\r\n");
            RequestMotorIdle(slot);
        }

        return;
    }

    /* 时间未到就返回，主循环仍能接收串口和CAN反馈 */
    if ((uint32_t)(now - slot->speed_step_tick) < 20U)
    {
        return;
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    SpeedStartStep next_step = SPEED_START_NONE;

    switch (slot->speed_step)
    {
        case SPEED_START_CLEAR_ERRORS:
            status = Motor_ClearErrors(slot->can, slot->motor.node_id);
            next_step = SPEED_START_IDLE;
            break;

        case SPEED_START_IDLE:
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id, STW_STATE_IDLE);
            next_step = SPEED_START_MODE;
            break;

        case SPEED_START_MODE:
            status = Motor_SetVelocityMode(slot->can, slot->motor.node_id);
            next_step = SPEED_START_ZERO;
            break;

        case SPEED_START_ZERO:
            /* 先给零速度，避免重新闭环时沿用驱动器里的旧速度 */
            status = Motor_SetVelocity(
                slot->can, slot->motor.node_id, 0.0f);
            next_step = SPEED_START_CLOSED_LOOP;
            break;

        case SPEED_START_CLOSED_LOOP:
            /* 保存此前的心跳时间，后面必须等新的心跳 */
            slot->speed_heartbeat_tick = slot->motor.heartbeat_tick;
            status = Motor_SetAxisState(
                slot->can, slot->motor.node_id, STW_STATE_CLOSED_LOOP);
            next_step = SPEED_START_WAIT_HEARTBEAT;
            break;

        case SPEED_START_SET_VELOCITY:
            status = Motor_SetVelocity(
                slot->can, slot->motor.node_id, slot->speed_target_rev_s);
            next_step = SPEED_START_NONE;
            break;

        default:
            Motor_Print(slot, "SPEED START ABORTED: INVALID STEP\r\n");
            RequestMotorIdle(slot);
            return;
    }

    if (status != HAL_OK)
    {
        Motor_Print(slot, "SPEED START TX FAIL\r\n");
        RequestMotorIdle(slot);
        return;
    }

    /* 本步成功入队，记录下一步及开始等待的时间 */
    slot->speed_step = next_step;
    slot->speed_step_tick = HAL_GetTick();

    if (next_step == SPEED_START_NONE)
    {
        /* 走到这里才说明驱动器已确认闭环，目标速度也确实发出去了 */
        Motor_Print(slot, slot->speed_target_rev_s >= 0.0f ?
                    "MOTOR FORWARD\r\n" : "MOTOR REVERSE\r\n");
    }
}

/* 单电机指令继续使用这个入口，保留原来的行为 */
static void MoveToAngle(MotorSlot *slot, float angle_deg)
{
    float target_rev;

    /* 先检查；失败时立即退出，绝不发送目标 */
    if (PrepareAngleTarget(slot, angle_deg, &target_rev) == 0U)
    {
        return;
    }

    /* 检查通过后，才实际发送CAN位置命令 */
    if (Motor_SetPosition(
            slot->can, slot->motor.node_id, target_rev) != HAL_OK)
    {
        Motor_Print(slot, "POSITION TARGET TX FAIL\r\n");
        return;
    }

    char text[64];
    snprintf(text, sizeof(text),
             "TARGET SENT=%.2f deg\r\n", (double)angle_deg);
    Motor_Print(slot, text);
}

static void HandleCommand(MotorSlot *slot, uint8_t command)
{
        /* 停止未确认时，只允许再次X；状态查询不经过此函数 */
    if (slot->stop_step != MOTOR_STOP_NONE &&
        command != 'X' && command != 'x')
    {
        Motor_Print(slot, "STOP NOT CONFIRMED: WAIT OR RETRY X\r\n");
        return;
    }
    
    /* X即使离线也允许尝试发送退出闭环；其他操作需有近期心跳。 */
    if (command != 'X' && command != 'x' &&
        !MotorOnline(&slot->motor, HAL_GetTick()))
    {
        Motor_Print(slot, "OFFLINE: NO FRESH HEARTBEAT\r\n");
        return;
    }
    switch (command)
    {
        case 'S': case 's':
            /* 只登记，实际启动由ProcessSpeedStart分步推进 */
            StartSpeedRun(slot, TEST_SPEED_REV_S);
            break;
        case 'R': case 'r':
            StartSpeedRun(slot, -TEST_SPEED_REV_S);
            break;
        case 'X': case 'x':
            RequestMotorIdle(slot);
            break;
        case 'Z': case 'z':
            if (slot->motor.run_requested != 0U ||
                slot->motor.axis_state != STW_STATE_IDLE)
                Motor_Print(slot, "SEND X BEFORE Z\r\n");
            else if (slot->motor.feedback_valid == 0U ||
                     (uint32_t)(HAL_GetTick() - slot->motor.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
                     !isfinite(slot->motor.position_rev))
                Motor_Print(slot, "NO FRESH POSITION\r\n");
            else if (!isfinite(slot->motor.velocity_rev_s) ||
                     fabsf(slot->motor.velocity_rev_s) > 0.02f)
                Motor_Print(slot, "WAIT MOTOR STOP\r\n");
            else
            {
                /* 软件零点只改变显示基准，不触发驱动器校准。 */
                slot->motor.zero_position_rev = slot->motor.position_rev;
                slot->motor.zero_valid = 1U;
                Motor_Print(slot, "ZERO SET\r\n");
            }
            break;
        case 'P': case 'p':
            StartPositionHold(slot);
            break;
        case '+':
            /* 到软件零点正方向10°，不是增加10° */
            MoveToAngle(slot, 10.0f);
            break;

        case '-':
            /* 到软件零点负方向10° */
            MoveToAngle(slot, -10.0f);
            break;

        case '0':
            /* 数字0：回到软件零点，并保持位置 */
            MoveToAngle(slot, 0.0f);
            break;
        default:
            Motor_Print(slot, "UNKNOWN COMMAND\r\n");
            break;
    }
}
/* 输出状态时同时报告心跳在线和位置新鲜度。
 * OFFLINE时的state/error只是上次缓存，不能当作当前状态。
 */
static void PrintStatus(MotorSlot *slot)
{
    Motor_t *motor = &slot->motor;
    uint32_t now = HAL_GetTick();
    char text[150];
    uint8_t fresh = motor->feedback_valid != 0U &&
        (uint32_t)(now - motor->feedback_tick) <= FEEDBACK_TIMEOUT_MS;
    if (motor->feedback_valid != 0U && isfinite(motor->position_rev))
    {
        float angle = (motor->position_rev - motor->zero_position_rev) *
                      (360.0f / slot->gear_ratio);
        snprintf(text, sizeof(text),
                 "%s fresh=%u zero=%u ANGLE=%.2f deg pos_raw=%.3f state=%u error=0x%08lX\r\n",
                 MotorOnline(motor, now) ? "ONLINE" : "OFFLINE",
                 (unsigned int)fresh, (unsigned int)motor->zero_valid,
                 (double)angle, (double)motor->position_rev,
                 (unsigned int)motor->axis_state, (unsigned long)motor->axis_error);
    }
    else
    {
        snprintf(text, sizeof(text), "%s NO POSITION state=%u error=0x%08lX\r\n",
                 MotorOnline(motor, now) ? "ONLINE" : "OFFLINE",
                 (unsigned int)motor->axis_state, (unsigned long)motor->axis_error);
    }
    Motor_Print(slot, text);
}

/* 只读总线诊断：报告每条总线的收帧情况和FDCAN协议状态。
 * 不发送任何CAN帧，不改变电机状态，只读寄存器。
 *
 * 判读方法：
 *   rx=0 dropped=0 且不在busoff   → 总线上没有帧，查收发器供电和接线
 *   dropped>0                     → 帧在进来，但节点号不是配置值，看unk_id
 *   lasterr=位/填充/CRC错误, rec>0 → 收到乱码，查波特率和接线
 *   tec>=128 或 busoff=1          → 发送没人应答，总线上只有自己
 */
static void PrintCanDiag(void)
{
    char text[160];

    for (uint8_t bus = 0U; bus < CAN_BUS_COUNT; bus++)
    {
        if (can_buses[bus] == NULL)
        {
            snprintf(text, sizeof(text), "CAN%u NOT STARTED\r\n",
                     (unsigned int)(bus + 1U));
            UART_Print(text);
            continue;
        }

        FDCAN_ProtocolStatusTypeDef proto = {0};
        FDCAN_ErrorCountersTypeDef err = {0};
        uint32_t fifo = HAL_FDCAN_GetRxFifoFillLevel(
            can_buses[bus], FDCAN_RX_FIFO0);

        if (HAL_FDCAN_GetProtocolStatus(can_buses[bus], &proto) != HAL_OK ||
            HAL_FDCAN_GetErrorCounters(can_buses[bus], &err) != HAL_OK)
        {
            snprintf(text, sizeof(text), "CAN%u STATUS READ FAIL\r\n",
                     (unsigned int)(bus + 1U));
            UART_Print(text);
            continue;
        }

        snprintf(text, sizeof(text),
                 "CAN%u rx=%lu dropped=%lu unk_id=%lu fifo=%lu "
                 "tec=%lu rec=%lu busoff=%lu passive=%lu lasterr=%lu\r\n",
                 (unsigned int)(bus + 1U),
                 (unsigned long)bus_rx_count[bus],
                 (unsigned long)bus_rx_dropped[bus],
                 (unsigned long)bus_last_unknown_id[bus],
                 (unsigned long)fifo,
                 (unsigned long)err.TxErrorCnt,
                 (unsigned long)err.RxErrorCnt,
                 (unsigned long)proto.BusOff,
                 (unsigned long)proto.ErrorPassive,
                 (unsigned long)proto.LastErrorCode);
        UART_Print(text);
    }
}

/* 解析ID后将cursor移动到剩余参数；完整检查防止误选电机。 */
static MotorSlot *ParseMotor(char **cursor)
{
    char *end;
    errno = 0;
    long id = strtol(*cursor, &end, 10);
    if (end == *cursor || errno != 0 || id < 0 || id > 63 ||
        (*end != '\0' && !isspace((unsigned char)*end)))
    {
        UART_Print("INVALID NODE ID\r\n");
        return NULL;
    }
    while (isspace((unsigned char)*end)) end++;
    *cursor = end;
    MotorSlot *slot = FindMotor((uint8_t)id, ANY_BUS_INDEX);
    if (slot == NULL) UART_Print("NODE NOT CONFIGURED\r\n");
    return slot;
}
/* GROUP采用两个阶段：
 * 第一阶段解析并检查所有目标，不发送CAN。
 * 第二阶段全部检查通过后，再依次发送。
 */
static void HandleGroup(char *args)
{
    /* 一条指令中，每台电机最多出现一次 */
    typedef struct
    {
        MotorSlot *slot;
        float angle_deg;
        float target_rev;
    } GroupTarget;

    GroupTarget targets[MOTOR_COUNT];
    size_t count = 0U;
    char *cursor = args;

    /* 第一部分：解析ID:角度 */
    while (1)
    {
        while (isspace((unsigned char)*cursor)) cursor++;
        if (*cursor == '\0') break;

        if (count >= MOTOR_COUNT)
        {
            UART_Print("GROUP TOO MANY TARGETS\r\n");
            return;
        }

        char *end;

        errno = 0;
        long id = strtol(cursor, &end, 10);

        /* ID后必须紧跟冒号，例如8:5 */
        if (end == cursor || errno != 0 ||
            id < 0 || id > 63 || *end != ':')
        {
            UART_Print("FORMAT: GROUP 8:5 1:-5\r\n");
            return;
        }

        cursor = end + 1; /* 跳过冒号，开始读取角度 */

        errno = 0;
        float angle = strtof(cursor, &end);

        /* 一个角度结束后，只允许空白或整行结束 */
        if (end == cursor || errno != 0 || !isfinite(angle) ||
            (*end != '\0' && !isspace((unsigned char)*end)))
        {
            UART_Print("GROUP INVALID ANGLE\r\n");
            return;
        }

        MotorSlot *slot = FindMotor((uint8_t)id, ANY_BUS_INDEX);
        if (slot == NULL)
        {
            UART_Print("GROUP NODE NOT CONFIGURED\r\n");
            return;
        }

        /* 拒绝同一节点出现两次，避免目标含义不明确 */
        for (size_t i = 0U; i < count; i++)
        {
            if (targets[i].slot == slot)
            {
                Motor_Print(slot, "GROUP DUPLICATE NODE\r\n");
                return;
            }
        }

        targets[count].slot = slot;
        targets[count].angle_deg = angle;
        count++;
        cursor = end;
    }

    if (count == 0U)
    {
        UART_Print("FORMAT: GROUP 8:5 1:-5\r\n");
        return;
    }

    /* 第二部分：检查整组。
     * 任意一台不满足条件，本条GROUP就不发送任何目标。
     */
    for (size_t i = 0U; i < count; i++)
    {
        if (PrepareAngleTarget(
                targets[i].slot,
                targets[i].angle_deg,
                &targets[i].target_rev) == 0U)
        {
            UART_Print("GROUP REJECTED: NO TARGET SENT\r\n");
            return;
        }
    }

    /* 第三部分：依次发送。
     * 目标可能分布在不同总线上，必须用各电机自己的句柄发送。
     * CAN发送不是原子操作：中途失败时，之前的帧无法撤回。
     * 发送过程中不打印成功信息，减少两帧之间的串口延时。
     */
    size_t sent = 0U;

    for (size_t i = 0U; i < count; i++)
    {
        if (Motor_SetPosition(
                targets[i].slot->can,
                targets[i].slot->motor.node_id,
                targets[i].target_rev) != HAL_OK)
        {
            Motor_Print(targets[i].slot, "GROUP TARGET TX FAIL\r\n");
            break; /* 停止发送后续目标，不掩盖部分成功 */
        }

        sent++;
    }

    char text[80];
    snprintf(text, sizeof(text),
             "GROUP ENQUEUED=%u/%u\r\n",
             (unsigned int)sent, (unsigned int)count);
    UART_Print(text);

    if (sent != count)
    {
        UART_Print("GROUP INCOMPLETE: CHECK MOTORS; STOP ALL IF NEEDED\r\n");
    }
}

/* 支持POS 1 5、P 1、Z 1、X 1等；单字符指令始终控制默认节点8。
 * STATUS 1 / STATUS ALL用于查询，不会使电机运动。
 */
static void HandleLine(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    size_t length = strlen(line);
    while (length > 0U && isspace((unsigned char)line[length - 1U]))
        line[--length] = '\0';
    if (length == 0U) return;

    char *args = line;
    while (*args != '\0' && !isspace((unsigned char)*args)) args++;
    if (*args != '\0') *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

        /* 全部退出闭环：遍历电机表，逐台复用X指令。
     * 不把节点编号写死，后续增加电机表项后自动覆盖新节点。
     */
    if (strcmp(line, "STOP") == 0 && strcmp(args, "ALL") == 0)
    {
        for (size_t i = 0U; i < MOTOR_COUNT; i++)
        {
            /* &motors[i]：取第i台电机记录的地址。
             * HandleCommand会发送IDLE，并输出该节点的发送结果。
             * 即使某台发送失败，也继续尝试其余电机。
             */
            HandleCommand(&motors[i], 'X');
        }

        /* 发送入队不代表已经停止，真实状态仍需查看心跳 */
        UART_Print("CHECK STATUS ALL FOR IDLE\r\n");
        return;
    }
    if (strcmp(line, "STATUS") == 0 && strcmp(args, "ALL") == 0)
    {
        for (size_t i = 0U; i < MOTOR_COUNT; i++) PrintStatus(&motors[i]);
        return;
    }
    /* 总线诊断：只读，不带参数 */
    if (strcmp(line, "CAN") == 0 && *args == '\0')
    {
        PrintCanDiag();
        return;
    }
    /* 此时line是命令名，args是后面的参数文字 */
    if (strcmp(line, "GROUP") == 0)
    {
        HandleGroup(args);
        return;
    }
    uint8_t is_pos = strcmp(line, "POS") == 0;
    uint8_t is_status = strcmp(line, "STATUS") == 0;
    uint8_t is_single = strlen(line) == 1U && strchr("SsRrXxZzPp+-0", line[0]) != NULL;
    if (!is_pos && !is_status && !is_single)
    {
        UART_Print("UNKNOWN COMMAND\r\n");
        return;
    }

    MotorSlot *slot;
    if (is_single && *args == '\0')
        slot = FindMotor(DEFAULT_NODE_ID, ANY_BUS_INDEX);
    else slot = ParseMotor(&args);
    if (slot == NULL) return;

    if (is_pos)
    {
        char *end;
        errno = 0;
        float angle = strtof(args, &end);
        if (end == args || errno != 0 || !isfinite(angle))
        {
            Motor_Print(slot, "INVALID ANGLE\r\n");
            return;
        }
        while (isspace((unsigned char)*end)) end++;
        if (*end != '\0')
        {
            UART_Print("FORMAT: POS <ID> <ANGLE>\r\n");
            return;
        }
        MoveToAngle(slot, angle);
    }
    else if (*args != '\0') UART_Print("UNEXPECTED ARGUMENT\r\n");
    else if (is_status) PrintStatus(slot);
    else HandleCommand(slot, (uint8_t)line[0]);
}

/* 接收字符，遇到回车或换行才执行整行命令 */
static void ProcessUartByte(uint8_t byte)
{
    if (byte == '\r' || byte == '\n')
    {
        if (uart_line_overflow != 0U)
        {
            UART_Print("COMMAND TOO LONG\r\n");
        }
        else if (uart_line_lost != 0U)
        {
            UART_Print("RX OVERFLOW: LINE DISCARDED\r\n");
        }
        else if (uart_line_length > 0U)
        {
            /* C语言字符串必须以'\0'结束 */
            uart_line[uart_line_length] = '\0';
            HandleLine(uart_line);
        }

        /* 为下一行命令重新准备缓冲区 */
        uart_line_length = 0U;
        uart_line_overflow = 0U;
        uart_line_lost = 0U;
        return;
    }

    /* 本行已经作废，后续字符一直丢弃到换行 */
    if (uart_line_overflow != 0U || uart_line_lost != 0U)
    {
        return;
    }

    /* 留一个字节给字符串结束符'\0' */
    if (uart_line_length >= sizeof(uart_line) - 1U)
    {
        uart_line_overflow = 1U;
        return;
    }

    uart_line[uart_line_length++] = (char)byte;
}
HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can1,
                                 FDCAN_HandleTypeDef *can2,
                                 UART_HandleTypeDef *uart)
{
    if (can1 == NULL || can2 == NULL || uart == NULL) return HAL_ERROR;

    /* 先清空就绪标记：两条总线都启动成功前，MotorTest_Process不运行 */
    can_buses[0] = NULL;
    can_buses[1] = NULL;
    test_uart = NULL;

    if (BSP_CAN_Start(can1) != HAL_OK) return HAL_ERROR;
    if (BSP_CAN_Start(can2) != HAL_OK) return HAL_ERROR;

    can_buses[0] = can1;
    can_buses[1] = can2;
    test_uart = uart;

    /* 在打印提示之前就打开中断接收：
     * 下面几行横幅是阻塞发送，期间到达的指令也必须能进缓冲区。
     * 启动失败说明串口不会再收到数据，不能在初始化阶段被忽略。
     */
    if (BSP_UART_Start(uart) != HAL_OK) return HAL_ERROR;

    /* 上电清空各节点记录，软件零点必须分别重新设置。 */
    memset(motors, 0, sizeof(motors));
    for (size_t i = 0U; i < MOTOR_COUNT; i++)
    {
        motors[i].motor.node_id = motor_config[i].node_id;
        motors[i].gear_ratio = motor_config[i].gear_ratio;
        motors[i].bus_index = motor_config[i].bus_index;
        /* 每台电机绑定自己的总线，后续发送全部使用这个句柄 */
        motors[i].can = can_buses[motor_config[i].bus_index];
    }
    uart_line_length = 0U;
    uart_line_overflow = 0U;
    uart_line_lost = 0U;
    print_index = 0U;
    print_tick = 0U;
    memset(bus_rx_count, 0, sizeof(bus_rx_count));
    memset(bus_rx_dropped, 0, sizeof(bus_rx_dropped));
    memset(bus_last_unknown_id, 0, sizeof(bus_last_unknown_id));
    UART_Print("CAN LISTENING\r\n");
    UART_Print(
    "COMMANDS: S=FORWARD R=REVERSE X=IDLE Z=ZERO P=HOLD "
    "+=10deg -=-10deg 0=ZERO TARGET (DEFAULT ID=8)\r\n");
    UART_Print("NODES: 8=FDCAN1 1=FDCAN2; P/Z/X/S/R <ID>; POS <ID> <DEG>; STATUS <ID>/ALL\r\n");
    UART_Print("STOP ALL = REQUEST IDLE FOR ALL CONFIGURED MOTORS\r\n");
    UART_Print("GROUP EXAMPLE: GROUP 8:5 1:-5\r\n");
    UART_Print("CAN = BUS DIAGNOSTICS (READ ONLY)\r\n");
    return HAL_OK;
}

/* CAN ID高位携带节点地址，收到谁的帧就只更新谁的记录。
 * 节点号必须和总线同时匹配，否则另一条总线上的同号节点会污染本机记录。
 * 两条总线都要收：每条每次最多取16帧，及时排空积压，
 * 同时避免单条总线长时间占满主循环。
 * 两条总线的心跳都会翻转LED，因此LED只表示“CAN上有活动”。
 */
static void ReceiveMotorFrames(void)
{
    for (uint8_t bus = 0U; bus < CAN_BUS_COUNT; bus++)
    {
        if (can_buses[bus] == NULL) continue;

        for (uint8_t i = 0U; i < 16U; i++)
        {
            BSP_CAN_Frame frame;
            HAL_StatusTypeDef status =
                BSP_CAN_Receive(can_buses[bus], &frame);
            if (status == HAL_BUSY) break;
            if (status != HAL_OK) continue;
            bus_rx_count[bus]++;

            MotorSlot *slot = FindMotor((uint8_t)(frame.id >> 5U), bus);
            if (slot == NULL)
            {
                /* 帧确实进来了，只是节点号没有配置：记录下来供CAN命令显示，
                 * 否则这里静默丢弃，串口上完全看不出区别。
                 */
                bus_rx_dropped[bus]++;
                bus_last_unknown_id[bus] = frame.id >> 5U;
                continue;
            }
            STW_RxResult result =
                Motor_ParseFrame(&slot->motor, &frame, HAL_GetTick());
            if (result == STW_RX_HEARTBEAT)
                HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }
    }
}

void MotorTest_Process(void)
{
    /* 两条总线都启动成功、并绑定好串口之后才允许运行 */
    if (can_buses[0] == NULL || test_uart == NULL) return;
    /* 先处理反馈，尽量用最新状态检查串口命令。 */
    ReceiveMotorFrames();

    /* 字节由串口中断搬进板级缓冲区，这里只负责取走。
     * 溢出说明缓冲区满时有字节被丢，正在拼的那一行已经不完整。
     */
    if (BSP_UART_TakeOverflow() != 0U)
    {
        uart_line_lost = 1U;
    }

    /* 每次最多取32字节：整屏粘贴时也要让出主循环去收CAN反馈 */
    for (uint8_t i = 0U; i < 32U; i++)
    {
        uint8_t byte;
        if (BSP_UART_Read(&byte) == 0U) break;
        ProcessUartByte(byte);
    }
    ReceiveMotorFrames();
    /* 先推进所有停止任务，再考虑启动，停止优先 */
    for (size_t i = 0U; i < MOTOR_COUNT; i++)
    {
        ProcessMotorStop(&motors[i]);
    }

    for (size_t i = 0U; i < MOTOR_COUNT; i++)
    {
        if (motors[i].stop_step == MOTOR_STOP_NONE)
        {
            /* 两条启动流程互斥，同时最多只有一条在推进 */
            ProcessPositionStart(&motors[i]);
            ProcessSpeedStart(&motors[i]);
        }
    }

    /* 每秒只打印一台，轮流输出，避免节点增加后刷屏。
     * 两节点时每台每2秒显示一次；状态更新仍持续进行。
     */
    if ((uint32_t)(HAL_GetTick() - print_tick) >= PRINT_PERIOD_MS)
    {
        print_tick = HAL_GetTick();
        PrintStatus(&motors[print_index]);
        print_index = (print_index + 1U) % MOTOR_COUNT;
    }
}
