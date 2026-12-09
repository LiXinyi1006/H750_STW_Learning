#include "bsp_lcd.h"
#include "stm32h7xx_hal.h"

/* WeAct MiniSTM32H7xx 03-LCD_Test, 0.96-inch HannStar panel.
 * SPI4 mode 0, 8-bit MSB first, software CS. This display only needs writes.
 * The demo resets the panel through ST7735 commands. PE10 drives backlight. */
#define LCD_BL GPIO_PIN_10
#define LCD_CS GPIO_PIN_11
#define LCD_DC GPIO_PIN_13
#define LCD_SPI_PINS (GPIO_PIN_12 | GPIO_PIN_14)
#define LCD_X_OFFSET 1U
#define LCD_Y_OFFSET 26U
#define LCD_SPI_TIMEOUT_MS 2U

typedef struct
{
    uint8_t command;
    uint8_t size;
    uint8_t wait_ms;
    uint8_t data[16];
} PanelStep;

/* Register settings from the HannStar 160x80 profile in 03-LCD_Test.
 * 0x36 selects landscape rotated 180 degrees and the panel's BGR order. */
static const PanelStep panel[] = {
    {0x01, 0, 120, {0}},   /* SWRESET */
    {0x01, 0, 120, {0}},
    {0x11, 0, 120, {0}},   /* SLPOUT */
    {0xB1, 3, 0, {0x01, 0x2C, 0x2D}},
    {0xB2, 3, 0, {0x01, 0x2C, 0x2D}},
    {0xB3, 6, 0, {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}},
    {0xB4, 1, 0, {0x07}},
    {0xC0, 3, 0, {0xA2, 0x02, 0x84}},
    {0xC1, 1, 0, {0xC5}},
    {0xC2, 2, 0, {0x0A, 0x00}},
    {0xC3, 2, 0, {0x8A, 0x2A}},
    {0xC4, 2, 0, {0x8A, 0xEE}},
    {0xC5, 1, 0, {0x0E}},
    {0x21, 0, 0, {0}},    /* INVON */
    {0x3A, 1, 0, {0x05}}, /* COLMOD RGB565 */
    {0xE0, 16, 0, {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D,
                   0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10}},
    {0xE1, 16, 0, {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D,
                   0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10}},
    {0x13, 0, 10, {0}},   /* NORON */
    {0x29, 0, 10, {0}},   /* DISPON */
    {0x36, 1, 0, {0xA8}}, /* MADCTL */
};

static SPI_HandleTypeDef lcd_spi;
static BSP_LCD_Status status;
static uint8_t panel_step;
static uint32_t previous_step_at;
static uint8_t wait_ms;
static bool backlight_on;

static void BacklightOff(void)
{
    GPIOE->BSRR = LCD_BL;
    GPIO_InitTypeDef pin = {0};
    pin.Pin = LCD_BL;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOE, &pin);
    if (backlight_on)
    {
        TIM1->CR1 = 0U;
        __HAL_RCC_TIM1_CLK_DISABLE();
        backlight_on = false;
    }
}

static void BacklightOn(void)
{
    /* PE10 goes to the gate of a P-channel MOSFET. Use the WeAct demo's
     * TIM1 CH2N PWM1 configuration with 10% active-low duty. */
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM1_FORCE_RESET();
    __HAL_RCC_TIM1_RELEASE_RESET();
    TIM1->PSC = 12U - 1U;
    TIM1->ARR = 1000U - 1U;
    TIM1->CCR2 = 100U;
    TIM1->CCMR1 = TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1;
    TIM1->CCER = TIM_CCER_CC2NE | TIM_CCER_CC2NP;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->CR1 = TIM_CR1_CEN;

    GPIO_InitTypeDef pin = {0};
    pin.Pin = LCD_BL;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &pin);
    backlight_on = true;
}

static bool Failed(void)
{
    return status.state == BSP_LCD_SPI_INIT_FAILED || status.state == BSP_LCD_SPI_TX_FAILED;
}

static bool Transmit(const uint8_t *bytes, uint16_t size, uint32_t start,
                     uint8_t command, bool data_phase)
{
    uint32_t elapsed = HAL_GetTick() - start;
    HAL_StatusTypeDef result = HAL_TIMEOUT;
    /* All transfers in a scanline share one timeout budget. */
    if (elapsed < LCD_SPI_TIMEOUT_MS)
        result = HAL_SPI_Transmit(&lcd_spi, bytes, size, LCD_SPI_TIMEOUT_MS - elapsed);
    if (result == HAL_OK)
        return true;

    status.state = BSP_LCD_SPI_TX_FAILED;
    status.command = command;
    status.data_phase = data_phase;
    status.hal_status = (uint8_t)result;
    status.hal_error = HAL_SPI_GetError(&lcd_spi);
    return false;
}

static bool Command(uint8_t command, const uint8_t *data, uint16_t size, uint32_t start)
{
    GPIOE->BSRR = (uint32_t)(LCD_CS | LCD_DC) << 16;
    bool ok = Transmit(&command, 1U, start, command, false);
    if (ok && size != 0U)
    {
        GPIOE->BSRR = LCD_DC;
        ok = Transmit(data, size, start, command, true);
    }
    GPIOE->BSRR = LCD_CS;
    if (!ok)
    {
        BacklightOff();
        __HAL_RCC_SPI4_FORCE_RESET();
        __HAL_RCC_SPI4_RELEASE_RESET();
    }
    return ok;
}

void BSP_LCD_Init(uint32_t now)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SPI4_CONFIG(RCC_SPI4CLKSOURCE_D2PCLK2);
    __HAL_RCC_SPI4_CLK_ENABLE();
    __HAL_RCC_SPI4_FORCE_RESET();
    __HAL_RCC_SPI4_RELEASE_RESET();
    GPIOE->BSRR = LCD_CS | LCD_DC;
    BacklightOff();

    GPIO_InitTypeDef pin = {0};
    pin.Pin = LCD_CS | LCD_DC;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOE, &pin);
    pin.Pin = LCD_SPI_PINS;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    pin.Alternate = GPIO_AF5_SPI4;
    HAL_GPIO_Init(GPIOE, &pin);

    /* Same bus mode as 03-LCD_Test. The LCD uses PE14 for bidirectional SDA.
     * HAL_SPI_Transmit sets HDDIR before each transfer. PCLK2 / 8 = 15 MHz. */
    lcd_spi = (SPI_HandleTypeDef){0};
    lcd_spi.Instance = SPI4;
    lcd_spi.Init = (SPI_InitTypeDef){
        .Mode = SPI_MODE_MASTER,
        .Direction = SPI_DIRECTION_1LINE,
        .DataSize = SPI_DATASIZE_8BIT,
        .CLKPolarity = SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_1EDGE,
        .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8,
        .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE,
        .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        .NSSPMode = SPI_NSS_PULSE_ENABLE,
        .NSSPolarity = SPI_NSS_POLARITY_LOW,
        .FifoThreshold = SPI_FIFO_THRESHOLD_01DATA,
        .MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE
    };
    status = (BSP_LCD_Status){.state = BSP_LCD_INITIALIZING};
    HAL_StatusTypeDef result = HAL_SPI_Init(&lcd_spi);
    if (result != HAL_OK)
    {
        status.state = BSP_LCD_SPI_INIT_FAILED;
        status.hal_status = (uint8_t)result;
        status.hal_error = HAL_SPI_GetError(&lcd_spi);
    }
    panel_step = 0U;
    previous_step_at = now;
    wait_ms = 120U;
}

bool BSP_LCD_Ready(uint32_t now)
{
    if (Failed() || (uint32_t)(now - previous_step_at) < wait_ms)
        return false;
    if (panel_step == sizeof(panel) / sizeof(panel[0]))
    {
        if (status.state == BSP_LCD_INITIALIZING)
            status.state = BSP_LCD_DRAWING;
        return true;
    }

    const PanelStep *step = &panel[panel_step++];
    if (Command(step->command, step->data, step->size, now))
    {
        previous_step_at = HAL_GetTick();
        wait_ms = step->wait_ms;
    }
    return false;
}

bool BSP_LCD_WriteLine(uint8_t y, const uint8_t pixels[2U * BSP_LCD_WIDTH])
{
    if (Failed() || y >= BSP_LCD_HEIGHT)
        return false;

    uint8_t row = y + LCD_Y_OFFSET;
    const uint8_t columns[] = {0U, LCD_X_OFFSET, 0U, LCD_X_OFFSET + BSP_LCD_WIDTH - 1U};
    const uint8_t rows[] = {0U, row, 0U, row};
    uint32_t start = HAL_GetTick();
    bool ok = Command(0x2A, columns, sizeof(columns), start) &&
              Command(0x2B, rows, sizeof(rows), start) &&
              Command(0x2C, pixels, 2U * BSP_LCD_WIDTH, start);
    /* First full frame clears panel RAM before the backlight turns on. */
    if (ok && y == BSP_LCD_HEIGHT - 1U && !backlight_on)
    {
        BacklightOn();
        status.state = BSP_LCD_FRAME_SENT;
    }
    return ok;
}

BSP_LCD_Status BSP_LCD_GetStatus(void)
{
    return status;
}
