/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 一台电机的数据记录 */
typedef struct
{
    uint8_t node_id;           /* 这台电机的CAN节点ID，将地址与自身状态绑定 */
    float position_rev;       /* 电机轴累计位置，单位：转 */
    float velocity_rev_s;     /* 电机轴速度，单位：转/秒 */
    float zero_position_rev;  /* 软件零点对应的位置 */

    uint8_t run_requested;    /* 程序已发送启动请求，不代表实际启动成功 */
    uint8_t feedback_updated; /* 收到新位置反馈后置1，打印后清零 */
    uint8_t feedback_valid;   /* 是否收到过位置反馈 */
    uint8_t zero_valid;       /* 是否执行过软件设零 */

    uint32_t feedback_tick;   /* 最近一次接收位置反馈的时间，单位ms */
} Motor_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_NODE_ID        8U
#define MOTOR_TEST_SPEED     3.0f
/* 由节点ID和命令ID共同生成CAN报文ID */
#define MOTOR_CAN_ID(node_id, cmd_id) \
    (((uint32_t)(node_id) << 5U) | (uint32_t)(cmd_id))
// #define POSITION_KP           1.0f  /* 误差1°，输出轴速度为1°/s */
// #define POSITION_MAX_SPEED   15.0f  /* 输出轴最大速度：15°/s */
// #define POSITION_TOLERANCE    1.0f  /* 误差进入±1°时发送零速度 */
// #define POSITION_PERIOD_MS    20U  /* 约每20ms计算一次 */
#define FEEDBACK_TIMEOUT_MS  500U  /* 超过500ms无位置反馈则退出 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static FDCAN_RxHeaderTypeDef can_rx_header;
static uint8_t can_rx_data[8];
static uint8_t uart_rx_byte;





/* 控制串口打印频率 */
static uint32_t feedback_print_tick = 0U;/* 串口显示的计时 */
/* 记录零点对应的电机轴位置 */






// static uint32_t position_control_tick = 0U;
// static uint32_t position_start_tick = 0U;
/* 创建节点8的数据记录，所有成员初始值均为0 */
/* 指定节点8；其他未指定成员自动初始化为0。 */
static Motor_t motor8 = {
    .node_id = MOTOR_NODE_ID
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_FDCAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static HAL_StatusTypeDef CAN_Send(uint32_t id,
                                  uint8_t *data,
                                  uint32_t data_length)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    tx_header.Identifier          = id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = data_length;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1, &tx_header, data);
}
static void UART_Print(const char *text)
{
    HAL_UART_Transmit(&huart1,
                      (uint8_t *)text,
                      strlen(text),
                      HAL_MAX_DELAY);
}
/* node_id：电机编号；state：请求的运行状态 */
static void Motor_SetAxisState(uint8_t node_id, uint32_t state)
{
    uint8_t data[8] = {0};

    /*
     * STM32使用小端格式。
     * 将32位状态值复制到CAN数据前4字节。
     */
    memcpy(&data[0], &state, sizeof(state));

   CAN_Send(MOTOR_CAN_ID(node_id, 0x07U),
             data,
             FDCAN_DLC_BYTES_4);
}
/* 为指定节点选择驱动器内部的速度控制模式 */
static void Motor_SetVelocityMode(uint8_t node_id)
{
    uint8_t data[8] = {0};

    uint32_t controller_mode = 2U;
    uint32_t input_mode = 1U;

    memcpy(&data[0],
           &controller_mode,
           sizeof(controller_mode));

    memcpy(&data[4],
           &input_mode,
           sizeof(input_mode));

    CAN_Send(MOTOR_CAN_ID(node_id, 0x0BU),
             data,
             FDCAN_DLC_BYTES_8);
}
/* velocity：电机轴目标速度，单位rev/s */
static HAL_StatusTypeDef Motor_SetVelocity(uint8_t node_id,
                                           float velocity)
{
    uint8_t data[8] = {0};
    float torque_feedforward = 0.0f;

    /* 前4字节为速度，单位rev/s */
    memcpy(&data[0],
           &velocity,
           sizeof(velocity));

    /* 后4字节为力矩前馈，当前设置为0 */
    memcpy(&data[4],
           &torque_feedforward,
           sizeof(torque_feedforward));

    return CAN_Send(MOTOR_CAN_ID(node_id, 0x0DU),
                data,
                FDCAN_DLC_BYTES_8);
}
/* motor指向本次操作的电机记录，通过指针更新该电机自身的状态。 */
static void Motor_Start(Motor_t *motor, float velocity)
{
    /* 防止访问空指针。 */
    if (motor == NULL)
    {
        return;
    }

    /* 从传入记录取出节点ID，沿用下面的CAN发送接口。 */
    uint8_t node_id = motor->node_id;
    uint8_t data[8] = {0};

    /*
     * 如果已经运行，不需要重新切换状态，
     * 直接改变速度和方向。
     */
    if (motor->run_requested != 0U)
    {
        Motor_SetVelocity(node_id, velocity);

        if (velocity > 0.0f)
        {
            UART_Print("MOTOR FORWARD\r\n");
        }
        else
        {
            UART_Print("MOTOR REVERSE\r\n");
        }

        return;
    }

    /* 1. 清除错误，命令ID为0x18 */
    CAN_Send(MOTOR_CAN_ID(node_id, 0x18U),
             data,
             FDCAN_DLC_BYTES_0);

    HAL_Delay(20);

    /* 2. 先进入IDLE */
    Motor_SetAxisState(node_id, 1U);
    HAL_Delay(20);

    /* 3. 设置速度控制模式 */
    Motor_SetVelocityMode(node_id);
    HAL_Delay(20);
    /* 避免进入闭环时使用上次残留的速度目标 */
    Motor_SetVelocity(node_id, 0.0f);
    HAL_Delay(20);
    /* 4. 进入闭环 */
    Motor_SetAxisState(node_id, 8U);
    HAL_Delay(200);

    /* 5. 发送目标速度 */
    Motor_SetVelocity(node_id, velocity);

    /* 仅记录已请求启动，实际运行状态仍需心跳确认。 */
    motor->run_requested = 1U;

    if (velocity > 0.0f)
    {
        UART_Print("MOTOR FORWARD\r\n");
    }
    else
    {
        UART_Print("MOTOR REVERSE\r\n");
    }
}
/* 停止传入的电机，避免所有节点共用节点8的运行标志。 */
static void Motor_Stop(Motor_t *motor)
{
    if (motor == NULL)
    {
        return;
    }

    uint8_t node_id = motor->node_id;
    if (motor->run_requested == 0U)
    {
        UART_Print("MOTOR ALREADY IDLE\r\n");
        return;
    }

    /* 先发送零速度 */
    Motor_SetVelocity(node_id, 0.0f);
    HAL_Delay(100);

    /* 再退出闭环，回到IDLE */
    Motor_SetAxisState(node_id, 1U);

    motor->run_requested = 0U;

    UART_Print("MOTOR STOPPED\r\n");
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
 MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
FDCAN_FilterTypeDef can_filter = {0};

/* 接收所有11位标准CAN帧 */
can_filter.IdType       = FDCAN_STANDARD_ID;
can_filter.FilterIndex  = 0;
can_filter.FilterType   = FDCAN_FILTER_MASK;
can_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
can_filter.FilterID1    = 0x000;
can_filter.FilterID2    = 0x000;

if (HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter) != HAL_OK)
{
    Error_Handler();
}

if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
{
    Error_Handler();
}

HAL_UART_Transmit(&huart1,
                  (uint8_t *)"CAN LISTENING\r\n",
                  sizeof("CAN LISTENING\r\n") - 1U,
                  HAL_MAX_DELAY);

      
UART_Print("COMMANDS: S=FORWARD R=REVERSE X=STOP\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 有新反馈时，最多每200ms打印一次 */
if ((motor8.feedback_updated != 0U) &&
    ((uint32_t)(HAL_GetTick() - feedback_print_tick) >= 1000U))
{
    feedback_print_tick = HAL_GetTick();
    motor8.feedback_updated = 0U;

    /* 根据实测：输出轴一圈对应8个电机轴转数 */
float output_angle =
    (motor8.position_rev - motor8.zero_position_rev) * 45.0f;

char text[100];

snprintf(text, sizeof(text),
         "ANGLE=%.2f deg pos_raw=%.3f\r\n",
         (double)output_angle,
         (double)motor8.position_rev );

UART_Print(text);
}
if (HAL_UART_Receive(&huart1,
                     &uart_rx_byte,
                     1U,
                     0U) == HAL_OK)
{
    switch (uart_rx_byte)
    {
       case 'S':
case 's':
    /* 当前仍以节点8验证正转 */
    Motor_Start(&motor8, MOTOR_TEST_SPEED); /* &取得节点8记录的地址 */
    break;

case 'R':
case 'r':
    /* 同一个节点，传入负速度 */
    Motor_Start(&motor8, -MOTOR_TEST_SPEED); /* 使用同一记录，速度取负 */
    break;

case 'X':
case 'x':
    /* 停止当前测试节点 */
    Motor_Stop(&motor8); /* 传入要停止的电机记录 */
    break;

case 'Z':
case 'z':
    if (motor8.run_requested != 0U)
    {
        UART_Print("SEND X BEFORE Z\r\n");
    }
    else if ((motor8.feedback_valid == 0U) ||
             ((uint32_t)(HAL_GetTick() - motor8.feedback_tick)
                 > FEEDBACK_TIMEOUT_MS) ||
             !isfinite(motor8.position_rev ))
    {
        UART_Print("NO FRESH POSITION\r\n");
    }
    else
    {
        motor8.zero_position_rev = motor8.position_rev ;
        motor8.zero_valid = 1U;  /* 记录节点8已经设置软件零点 */
        UART_Print("ZERO SET\r\n");
    }
    break;
    }
}

    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
{
    if (HAL_FDCAN_GetRxMessage(&hfdcan1,
                               FDCAN_RX_FIFO0,
                               &can_rx_header,
                               can_rx_data) == HAL_OK)
    {
        /* CAN ID低5位是命令ID，0x01表示Heartbeat */
        /* 收到任意标准CAN帧都进行提示 */
/* 节点8的心跳帧ID为0x101 */
/* 当前测试节点的心跳 */
if (can_rx_header.Identifier == MOTOR_CAN_ID(MOTOR_NODE_ID, 0x01U))
{
    uint32_t axis_error =
        ((uint32_t)can_rx_data[0]) |
        ((uint32_t)can_rx_data[1] << 8) |
        ((uint32_t)can_rx_data[2] << 16) |
        ((uint32_t)can_rx_data[3] << 24);

    uint8_t axis_state = can_rx_data[4];

    // char heartbeat_text[80];

    // int length = snprintf(heartbeat_text,
    //                       sizeof(heartbeat_text),
    //                       "HEARTBEAT state=%u error=0x%08lX flags=0x%02X\r\n",
    //                       axis_state,
    //                       (unsigned long)axis_error,
    //                       can_rx_data[5]);

    // HAL_UART_Transmit(&huart1,
    //                   (uint8_t *)heartbeat_text,
    //                   length,
    //                   HAL_MAX_DELAY);

    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}
/* 节点8的位置/速度反馈：(8 << 5) | 0x09 = 0x109 */
if ((can_rx_header.IdType == FDCAN_STANDARD_ID) &&
    (can_rx_header.RxFrameType == FDCAN_DATA_FRAME) &&
    (can_rx_header.Identifier == MOTOR_CAN_ID(MOTOR_NODE_ID, 0x09U)) &&
    (can_rx_header.DataLength == FDCAN_DLC_BYTES_8))
{
    /* 前4字节：位置；后4字节：速度 */
    memcpy(&motor8.position_rev , &can_rx_data[0], sizeof(float));
    memcpy(&motor8.velocity_rev_s, &can_rx_data[4], sizeof(float));

    motor8.feedback_updated = 1U;
    motor8.feedback_valid = 1U;
    motor8.feedback_tick = HAL_GetTick();
}
    }
}
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  RCC_OscInitStruct.PLL.PLLR = 8;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = ENABLE;
  hfdcan1.Init.NominalPrescaler = 3;
  hfdcan1.Init.NominalSyncJumpWidth = 10;
  hfdcan1.Init.NominalTimeSeg1 = 29;
  hfdcan1.Init.NominalTimeSeg2 = 10;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 8;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 3;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
