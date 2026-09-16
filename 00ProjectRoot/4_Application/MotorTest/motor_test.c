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

static void UART_Print(const char *text)
{
    HAL_UART_Transmit(test_uart, (uint8_t *)text, (uint16_t)strlen(text), HAL_MAX_DELAY);
}

static void HandleCommand(uint8_t command)
{
    switch (command)
    {
        case 'S': case 's':
            if (Motor_Start(test_can, &motor8, TEST_SPEED_REV_S) == HAL_OK)
                UART_Print("MOTOR FORWARD\r\n");
            else UART_Print("MOTOR TX FAIL\r\n");
            break;
        case 'R': case 'r':
            if (Motor_Start(test_can, &motor8, -TEST_SPEED_REV_S) == HAL_OK)
                UART_Print("MOTOR REVERSE\r\n");
            else UART_Print("MOTOR TX FAIL\r\n");
            break;
        case 'X': case 'x':
            if (motor8.run_requested == 0U)
                UART_Print("MOTOR ALREADY IDLE\r\n");
            else if (Motor_Stop(test_can, &motor8) == HAL_OK)
                UART_Print("MOTOR STOPPED\r\n");
            else UART_Print("MOTOR TX FAIL\r\n");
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
    UART_Print("COMMANDS: S=FORWARD R=REVERSE X=STOP Z=ZERO\r\n");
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
        snprintf(text, sizeof(text), "ANGLE=%.2f deg pos_raw=%.3f\r\n",
                 (double)angle_deg, (double)motor8.position_rev);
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
