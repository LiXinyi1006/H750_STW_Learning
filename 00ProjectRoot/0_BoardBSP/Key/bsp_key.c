#include "bsp_key.h"

/* 板载用户按键 K1。这块板子上PC13没有第二个用途：
 * 工程占用的脚只有PA9/PA10(USART1)、PA13/PA14(SWD)、PB12/PB13(FDCAN2)、
 * PD0/PD1(FDCAN1)、PE3(LED)、PH0/PH1(晶振)，GPIOC整个端口的时钟
 * 在加入本模块之前根本没使能。
 *
 * 所以这里直接写死，也不进配置表——板级文件本来就是"这块板子怎么接的"的答案，
 * 多一层配置只是把同一个事实写两遍。
 *
 * 按下为高，所以触发沿是上升沿。
 * 依据是两块上游的板级定义（Zephyr的weact,mini-stm32h743和RT-Thread的
 * stm32h750-weact-ministm32h7xx），都把PC13写成ACTIVE_HIGH + PULL_DOWN。
 *
 * 注意那个PULL_DOWN是**固件配的**，不保证板上真有下拉电阻——
 * 所以这里的内部下拉是必需的，不是"再补一道"：少了它，松手时引脚悬空，
 * 读到的值随机，而随机的高电平就是一次误急停。
 *
 * PC13在H7上属于备份域，作输出时驱动能力受限（3mA），
 * 但作输入不受这条限制，按键这种用法是它最正常的用途。
 */
#define BSP_KEY_GPIO_PORT  GPIOC
#define BSP_KEY_GPIO_PIN   GPIO_PIN_13
#define BSP_KEY_EXTI_IRQn  EXTI15_10_IRQn

/* 中断里置位、主循环里取走。volatile是必需的：
 * 编译器看不到中断和主循环的先后关系，会把这里优化成"只读一次"。
 */
static volatile uint8_t key_pressed = 0U;

void BSP_Key_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = BSP_KEY_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING; /* 按下为高 */
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;       /* 必需，见文件头 */
    HAL_GPIO_Init(BSP_KEY_GPIO_PORT, &GPIO_InitStruct);

    /* 优先级排在串口之下：串口是USART1的抢占优先级5（stm32h7xx_hal_msp.c:261），
     * 这里给6，数值更大、抢占级更低。
     *
     * 为什么按键反而要让路：按下的那一瞬间已经被EXTI硬件锁在挂起位上了，
     * 中断晚几微秒进来，读到的仍然是同一次按下，不会丢。而串口那边晚一点
     * 处理就可能丢字节——115200下一个字节只待86微秒，丢一个字节的代价
     * 是一条命令被截断，比晚知道"有人按了键"难查得多。
     *
     * 分组用的是HAL_Init里的默认值NVIC_PRIORITYGROUP_4（stm32h7xx_hal.c:147），
     * 全部4位都是抢占位，所以6和5是真能分出先后的。
     */
    HAL_NVIC_SetPriority(BSP_KEY_EXTI_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(BSP_KEY_EXTI_IRQn);
}

uint8_t BSP_Key_TakePress(void)
{
    if (key_pressed == 0U) return 0U;
    key_pressed = 0U;
    return 1U;
}

uint8_t BSP_Key_IsDown(void)
{
    return (HAL_GPIO_ReadPin(BSP_KEY_GPIO_PORT, BSP_KEY_GPIO_PIN) ==
            GPIO_PIN_SET) ? 1U : 0U;
}

void BSP_Key_IRQHandler(void)
{
    /* 挂起位的清除和回调分发都由HAL做，本模块不重复实现 */
    HAL_GPIO_EXTI_IRQHandler(BSP_KEY_GPIO_PIN);
}

/* HAL的EXTI总回调。HAL_GPIO_EXTI_IRQHandler已经清过挂起位，
 * 这里只做"记下来"这一件事：不判断、不打印、不碰CAN。
 *
 * 打印特别不能做——BSP_UART_Write明确要求只在主循环上下文调用。
 * 以后板子上再加别的EXTI源，在这里按GPIO_Pin分发，和bsp_uart.c的
 * 回调按句柄分发是同一个路子。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BSP_KEY_GPIO_PIN)
    {
        key_pressed = 1U;
    }
}
