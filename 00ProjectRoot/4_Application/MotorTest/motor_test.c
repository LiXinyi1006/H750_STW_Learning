#include "motor_test.h"
#include "stw_motor.h"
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

typedef struct
{
    Motor_t motor;
    float gear_ratio;
    uint8_t position_requested;
    uint8_t bus_index; /* 本电机所在总线，收帧时用它校验来源 */

    /* 指向本电机使用的CAN控制器，所有发送都使用它 */
    FDCAN_HandleTypeDef *can;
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
static void StartPositionHold(MotorSlot *slot)
{
    uint32_t now = HAL_GetTick();

    /* 必须先退出已有运行流程 */
    if (slot->motor.run_requested != 0U)
    {
        Motor_Print(slot, "SEND X BEFORE P\r\n");
        return;
    }

    /* 使用近期心跳确认驱动器处于IDLE，并且没有轴错误 */
    if (slot->motor.heartbeat_valid == 0U ||
        (uint32_t)(now - slot->motor.heartbeat_tick) > 1000U ||
        slot->motor.axis_state != STW_STATE_IDLE ||
        slot->motor.axis_error != 0U)
    {
        Motor_Print(slot, "NEED FRESH IDLE HEARTBEAT\r\n");
        return;
    }

    /* 当前目标来自反馈，因此必须保证反馈新鲜、数值有效 */
    if (slot->motor.feedback_valid == 0U ||
        (uint32_t)(now - slot->motor.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
        !isfinite(slot->motor.position_rev) ||
        !isfinite(slot->motor.velocity_rev_s))
    {
        Motor_Print(slot, "NO FRESH POSITION\r\n");
        return;
    }

    /* 等电机基本静止后再捕获当前位置 */
    if (fabsf(slot->motor.velocity_rev_s) > 0.02f)
    {
        Motor_Print(slot, "WAIT MOTOR STOP\r\n");
        return;
    }

    float hold_position = slot->motor.position_rev;
    HAL_StatusTypeDef status;

    /* 设置较低的轨迹速度及加减速度，单位以电机轴为准 */
    status = Motor_SetTrajectoryLimits(
        slot->can, slot->motor.node_id, 0.5f, 1.0f, 1.0f);
    if (status != HAL_OK)
    {
        Motor_Print(slot, "TRAJECTORY TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 选择驱动器位置控制＋梯形轨迹 */
    status = Motor_SetPositionMode(slot->can, slot->motor.node_id);
    if (status != HAL_OK)
    {
        Motor_Print(slot, "POSITION MODE TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 先写入当前位置作为目标，此时驱动器仍处于IDLE */
    status = Motor_SetPosition(
        slot->can, slot->motor.node_id, hold_position);
    if (status != HAL_OK)
    {
        Motor_Print(slot, "POSITION TARGET TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 最后请求闭环，使电机保持刚才的位置 */
    status = Motor_SetAxisState(
        slot->can, slot->motor.node_id, STW_STATE_CLOSED_LOOP);
    if (status != HAL_OK)
    {
        Motor_Print(slot, "CLOSED LOOP TX FAIL\r\n");
        return;
    }

    slot->motor.run_requested = 1U;
    slot->position_requested = 1U;

    /* 这里只确认命令已入队，不能直接宣布电机已经闭环 */
    Motor_Print(slot, "POSITION HOLD REQUESTED\r\n");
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
            /* 位置模式下，先X退出，再切换速度模式 */
            if (slot->position_requested != 0U)
            {
                Motor_Print(slot, "SEND X BEFORE S/R\r\n");
                break;
            }
            if (Motor_Start(slot->can, &slot->motor, TEST_SPEED_REV_S) == HAL_OK)
                Motor_Print(slot, "MOTOR FORWARD\r\n");
            else Motor_Print(slot, "MOTOR TX FAIL\r\n");
            break;
        case 'R': case 'r':
            /* 位置模式下，先X退出，再切换速度模式 */
            if (slot->position_requested != 0U)
            {
                Motor_Print(slot, "SEND X BEFORE S/R\r\n");
                break;
            }
            if (Motor_Start(slot->can, &slot->motor, -TEST_SPEED_REV_S) == HAL_OK)
                Motor_Print(slot, "MOTOR REVERSE\r\n");
            else Motor_Print(slot, "MOTOR TX FAIL\r\n");
            break;
        case 'X': case 'x':
            /* IDLE适用于退出速度模式和位置模式。
             * 位置模式下仅发送“零速度”并不能取消位置目标。
             */
            if (Motor_SetAxisState(
                    slot->can, slot->motor.node_id,
                    STW_STATE_IDLE) == HAL_OK)
            {
                slot->motor.run_requested = 0U;
                slot->position_requested = 0U;
                Motor_Print(slot, "IDLE REQUESTED\r\n");
            }
            else
            {
                Motor_Print(slot, "IDLE TX FAIL\r\n");
            }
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
        else if (uart_line_length > 0U)
        {
            /* C语言字符串必须以'\0'结束 */
            uart_line[uart_line_length] = '\0';
            HandleLine(uart_line);
        }

        /* 为下一行命令重新准备缓冲区 */
        uart_line_length = 0U;
        uart_line_overflow = 0U;
        return;
    }

    /* 本行已经过长，后续字符一直丢弃到换行 */
    if (uart_line_overflow != 0U)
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
    for (uint8_t i = 0U; i < 32U; i++)
    {
        uint8_t byte;
        if (HAL_UART_Receive(test_uart, &byte, 1U, 0U) != HAL_OK) break;
        ProcessUartByte(byte);
    }
    ReceiveMotorFrames();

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
