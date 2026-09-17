#include "motor_test.h"
#include "stw_motor.h"
#include "main.h" /* 应用决定LED提示，设备驱动不依赖板载LED */
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_NODE_ID          8U
#define TEST_SPEED_REV_S      3.0f
#define GEAR_RATIO            8.0f
#define FEEDBACK_TIMEOUT_MS   500U
#define PRINT_PERIOD_MS       1000U

static Motor_t motor8 = {.node_id = TEST_NODE_ID};
static FDCAN_HandleTypeDef *test_can;
static UART_HandleTypeDef *test_uart;
static uint32_t print_tick;
/* 记录软件已发出位置模式启动请求。
 * 真实闭环状态仍要看心跳中的axis_state。
 */
static uint8_t position_requested = 0U;

static void UART_Print(const char *text)
{
    HAL_UART_Transmit(test_uart, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}


/* 位置模式首次启动：先把目标设为当前位置，再请求闭环。
 * 这样可以避免沿用驱动器中残留的旧目标。
 */
static void StartPositionHold(void)
{
    uint32_t now = HAL_GetTick();

    /* 必须先退出已有运行流程 */
    if (motor8.run_requested != 0U)
    {
        UART_Print("SEND X BEFORE P\r\n");
        return;
    }

    /* 使用近期心跳确认驱动器处于IDLE，并且没有轴错误 */
    if (motor8.heartbeat_valid == 0U ||
        (uint32_t)(now - motor8.heartbeat_tick) > 1000U ||
        motor8.axis_state != STW_STATE_IDLE ||
        motor8.axis_error != 0U)
    {
        UART_Print("NEED FRESH IDLE HEARTBEAT\r\n");
        return;
    }

    /* 当前目标来自反馈，因此必须保证反馈新鲜、数值有效 */
    if (motor8.feedback_valid == 0U ||
        (uint32_t)(now - motor8.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
        !isfinite(motor8.position_rev) ||
        !isfinite(motor8.velocity_rev_s))
    {
        UART_Print("NO FRESH POSITION\r\n");
        return;
    }

    /* 等电机基本静止后再捕获当前位置 */
    if (fabsf(motor8.velocity_rev_s) > 0.02f)
    {
        UART_Print("WAIT MOTOR STOP\r\n");
        return;
    }

    float hold_position = motor8.position_rev;
    HAL_StatusTypeDef status;

    /* 设置较低的轨迹速度及加减速度，单位以电机轴为准 */
    status = Motor_SetTrajectoryLimits(
        test_can, motor8.node_id, 0.5f, 1.0f, 1.0f);
    if (status != HAL_OK)
    {
        UART_Print("TRAJECTORY TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 选择驱动器位置控制＋梯形轨迹 */
    status = Motor_SetPositionMode(test_can, motor8.node_id);
    if (status != HAL_OK)
    {
        UART_Print("POSITION MODE TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 先写入当前位置作为目标，此时驱动器仍处于IDLE */
    status = Motor_SetPosition(
        test_can, motor8.node_id, hold_position);
    if (status != HAL_OK)
    {
        UART_Print("POSITION TARGET TX FAIL\r\n");
        return;
    }
    HAL_Delay(20);

    /* 最后请求闭环，使电机保持刚才的位置 */
    status = Motor_SetAxisState(
        test_can, motor8.node_id, STW_STATE_CLOSED_LOOP);
    if (status != HAL_OK)
    {
        UART_Print("CLOSED LOOP TX FAIL\r\n");
        return;
    }

    motor8.run_requested = 1U;
    position_requested = 1U;

    /* 这里只确认命令已入队，不能直接宣布电机已经闭环 */
    UART_Print("POSITION HOLD REQUESTED\r\n");
}

/* 将输出轴目标角度换算成电机轴转数，再交给驱动器执行。
 * 本阶段只允许软件零点附近±10°，方便小范围验证。
 */
static void MoveToAngle(float angle_deg)
{
    uint32_t now = HAL_GetTick();

    /* 先用Z建立软件零点，目标角度才有明确参考 */
    if (motor8.zero_valid == 0U)
    {
        UART_Print("SET ZERO FIRST: X THEN Z\r\n");
        return;
    }

    /* 必须先用P进入位置控制 */
    if (position_requested == 0U ||
        motor8.run_requested == 0U)
    {
        UART_Print("SEND P FIRST\r\n");
        return;
    }

    /* 请求标志不能代替实际状态：检查近期心跳 */
    if (motor8.heartbeat_valid == 0U ||
        (uint32_t)(now - motor8.heartbeat_tick) > 1000U ||
        motor8.axis_state != STW_STATE_CLOSED_LOOP ||
        motor8.axis_error != 0U)
    {
        UART_Print("POSITION CONTROL NOT READY\r\n");
        return;
    }

    /* 没有近期位置反馈，就不下发新的运动目标 */
    if (motor8.feedback_valid == 0U ||
        (uint32_t)(now - motor8.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
        !isfinite(motor8.position_rev))
    {
        UART_Print("NO FRESH POSITION\r\n");
        return;
    }

    /* 这里只限制目标范围，不是完整的机械限位保护 */
    if (!isfinite(angle_deg) || fabsf(angle_deg) > 10.0f)
    {
        UART_Print("TARGET OUT OF TEST RANGE\r\n");
        return;
    }

    /* 输出轴360°对应电机轴8转 */
    float target_rev =
        motor8.zero_position_rev + angle_deg * GEAR_RATIO / 360.0f;

    if (Motor_SetPosition(
            test_can, motor8.node_id, target_rev) != HAL_OK)
    {
        UART_Print("POSITION TARGET TX FAIL\r\n");
        return;
    }

    /* SENT只表示发送入队，是否到位需要观察ANGLE */
    char text[64];
    snprintf(text, sizeof(text),
             "TARGET SENT=%.2f deg\r\n", (double)angle_deg);
    UART_Print(text);
}

static void HandleCommand(uint8_t command)
{
    switch (command)
    {
        case 'S': case 's':
                    /* 位置模式下，先X退出，再切换速度模式 */
            if (position_requested != 0U)
            {
                UART_Print("SEND X BEFORE S/R\r\n");
                break;
            }
            if (Motor_Start(test_can, &motor8, TEST_SPEED_REV_S) == HAL_OK)
                UART_Print("MOTOR FORWARD\r\n");
            else UART_Print("MOTOR TX FAIL\r\n");
            break;
        case 'R': case 'r':
                    /* 位置模式下，先X退出，再切换速度模式 */
            if (position_requested != 0U)
            {
                UART_Print("SEND X BEFORE S/R\r\n");
                break;
            }
            if (Motor_Start(test_can, &motor8, -TEST_SPEED_REV_S) == HAL_OK)
                UART_Print("MOTOR REVERSE\r\n");
            else UART_Print("MOTOR TX FAIL\r\n");
            break;
                case 'X': case 'x':
            /* IDLE适用于退出速度模式和位置模式。
             * 位置模式下仅发送“零速度”并不能取消位置目标。
             */
            if (Motor_SetAxisState(
                    test_can, motor8.node_id,
                    STW_STATE_IDLE) == HAL_OK)
            {
                motor8.run_requested = 0U;
                position_requested = 0U;
                UART_Print("IDLE REQUESTED\r\n");
            }
            else
            {
                UART_Print("IDLE TX FAIL\r\n");
            }
            break;
        case 'Z': case 'z':
            if (motor8.run_requested != 0U)
                UART_Print("SEND X BEFORE Z\r\n");
            else if (motor8.feedback_valid == 0U ||
                     (uint32_t)(HAL_GetTick() - motor8.feedback_tick) > FEEDBACK_TIMEOUT_MS ||
                     !isfinite(motor8.position_rev))
                UART_Print("NO FRESH POSITION\r\n");
            else
            {
                /* 软件零点只改变显示基准，不触发驱动器校准。 */
                motor8.zero_position_rev = motor8.position_rev;
                motor8.zero_valid = 1U;
                UART_Print("ZERO SET\r\n");
            }
            break;
                    case 'P': case 'p':
            StartPositionHold();
            break;
        case '+':
            /* 到软件零点正方向10°，不是增加10° */
            MoveToAngle(10.0f);
            break;

        case '-':
            /* 到软件零点负方向10° */
            MoveToAngle(-10.0f);
            break;

        case '0':
            /* 数字0：回到软件零点，并保持位置 */
            MoveToAngle(0.0f);
            break;    
        default:
            break;
    }
}

HAL_StatusTypeDef MotorTest_Init(FDCAN_HandleTypeDef *can, UART_HandleTypeDef *uart)
{
    if (can == NULL || uart == NULL) return HAL_ERROR;
    test_can = NULL;
    test_uart = NULL;
    HAL_StatusTypeDef status = BSP_CAN_Start(can);
    if (status != HAL_OK) return status;
    test_can = can;
    test_uart = uart;
    memset(&motor8, 0, sizeof(motor8));
    motor8.node_id = TEST_NODE_ID;
    print_tick = 0U;
    UART_Print("CAN LISTENING\r\n");
    UART_Print(
    "COMMANDS: S=FORWARD R=REVERSE X=IDLE Z=ZERO P=HOLD "
    "+=10deg -=-10deg 0=ZERO TARGET\r\n");
    return HAL_OK;
}

void MotorTest_Process(void)
{
    if (test_can == NULL || test_uart == NULL) return;
    /* 保留原调度顺序：定期显示、串口指令、接收一帧。
     * 后续多节点阶段再独立优化接收预算和非阻塞启停。 */
    if (motor8.feedback_updated != 0U &&
        (uint32_t)(HAL_GetTick() - print_tick) >= PRINT_PERIOD_MS)
    {
        print_tick = HAL_GetTick();
        motor8.feedback_updated = 0U;
        float angle_deg = (motor8.position_rev - motor8.zero_position_rev) * (360.0f / GEAR_RATIO);
        char text[100];
        /* state来自驱动器心跳；不是我们自己设置的请求标志 */
    snprintf(text, sizeof(text),
         "ANGLE=%.2f deg pos_raw=%.3f state=%u error=0x%08lX\r\n",
         (double)angle_deg,
         (double)motor8.position_rev,
         (unsigned int)motor8.axis_state,
         (unsigned long)motor8.axis_error);
        UART_Print(text);
    }

    uint8_t command;
    if (HAL_UART_Receive(test_uart, &command, 1U, 0U) == HAL_OK)
        HandleCommand(command);

    BSP_CAN_Frame frame;
    if (BSP_CAN_Receive(test_can, &frame) == HAL_OK)
    {
        STW_RxResult result = Motor_ParseFrame(&motor8, &frame, HAL_GetTick());
        if (result == STW_RX_HEARTBEAT)
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}
