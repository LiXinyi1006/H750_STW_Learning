#include "lcd_dashboard.h"
#include "bsp_lcd.h"
#include "force6d.h"
#include "imu_demo.h"
#include "m2006_app.h"
#include "motor_manager.h"
#include "spring_displacement.h"
#include <string.h>

#define REFRESH_MS 200U
#define CAN_RX_STALE_MS 1000U
#define ROW_HEIGHT 10U
#define ROW_COUNT (BSP_LCD_HEIGHT / ROW_HEIGHT)
#define COL_COUNT (BSP_LCD_WIDTH / 6U)
#define STATUS_COL 15U

#define WHITE 0xFFDEU
#define MUTED 0x9CF3U
#define GREEN 0x5E51U
#define AMBER 0xFECAU
#define RED   0xF34AU

/* 5x7 glyphs stored by row. The dashboard only needs uppercase ASCII. */
static const uint8_t digits[][7] = {
    {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
    {30,1,1,14,1,1,30}, {2,6,10,18,31,2,2}, {31,16,16,30,1,1,30},
    {6,8,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14},
    {14,17,17,15,1,2,12}
};
static const uint8_t letters[][7] = {
    {14,17,17,31,17,17,17}, {30,17,17,30,17,17,30}, {14,17,16,16,16,17,14},
    {30,17,17,17,17,17,30}, {31,16,16,30,16,16,31}, {31,16,16,30,16,16,16},
    {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17}, {14,4,4,4,4,4,14},
    {7,2,2,2,2,18,12}, {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17}, {17,25,21,19,17,17,17}, {14,17,17,17,17,17,14},
    {30,17,17,30,16,16,16}, {14,17,17,17,21,18,13}, {30,17,17,30,20,18,17},
    {15,16,16,14,1,1,30}, {31,4,4,4,4,4,4}, {17,17,17,17,17,17,14},
    {17,17,17,17,17,10,4}, {17,17,17,21,21,27,17}, {17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4}, {31,1,2,4,8,16,31}
};

typedef struct
{
    char text[COL_COUNT];
    uint16_t ink[COL_COUNT];
} TextRow;

static TextRow rows[ROW_COUNT];
/* Only one scanline is buffered, in ST7735 wire order. */
static uint8_t pixels[2U * BSP_LCD_WIDTH];
static uint8_t y = BSP_LCD_HEIGHT;
static uint32_t frame_at;
static uint32_t uptime_tick;
static uint32_t uptime_seconds;
static bool emergency;
static uint32_t bus_rx_count[2];
static uint32_t bus_rx_at[2];
static bool bus_rx_seen[2];

static uint8_t Glyph(char c, uint8_t line)
{
    if (c >= '0' && c <= '9')
        return digits[c - '0'][line];
    if (c >= 'A' && c <= 'Z')
        return letters[c - 'A'][line];
    if (c == '-' || c == '+')
        return line == 3U ? 14U : (c == '+' && line >= 2U && line <= 4U ? 4U : 0U);
    if (c == ':')
        return line == 2U || line == 4U ? 4U : 0U;
    if (c == '/')
        return (uint8_t)(1U << ((line * 4U) / 6U));
    return 0U;
}

static void Put(uint8_t row, uint8_t col, const char *text, uint16_t color)
{
    while (col < COL_COUNT && *text != '\0')
    {
        rows[row].text[col] = *text++;
        rows[row].ink[col++] = color;
    }
}

static void StwStatus(void)
{
    MotorManager_Status stw;
    if (MotorManager_GetStatus(8U, &stw) != MOTOR_MGR_ACCEPTED || !stw.online)
        Put(4, STATUS_COL, "OFFLINE", AMBER);
    else if (stw.axis_error != 0U)
        Put(4, STATUS_COL, "FAULT", RED);
    else if (stw.stop_failed)
        Put(4, STATUS_COL, "STOP FAIL", RED);
    else if (!stw.feedback_fresh)
        Put(4, STATUS_COL, stw.feedback_valid ? "STALE POS" : "NO POS", AMBER);
    else
        Put(4, STATUS_COL, "OK", GREEN);
}

static void ImuStatus(void)
{
    IMU_Demo_Snapshot imu;
    if (!IMU_Demo_GetSnapshot(&imu))
        Put(3, STATUS_COL, "NO INIT", RED);
    else if (imu.euler_fresh)
        Put(3, STATUS_COL, "OK", GREEN);
    else if (imu.euler_received || (imu.ever_received && !imu.online))
        Put(3, STATUS_COL, "STALE", AMBER);
    else
        Put(3, STATUS_COL, imu.online ? "NO EULER" : "WAIT", AMBER);
}

static void ForceStatus(uint32_t now)
{
    Force6D_DataState state = Force6D_GetLinkState(now);
    if (state == FORCE6D_FRESH)
        Put(6, STATUS_COL, "OK", GREEN);
    else
        Put(6, STATUS_COL, state == FORCE6D_WAITING ? "WAIT" : "STALE", AMBER);
}

static void AdcStatus(uint32_t now)
{
    /* A floating or disconnected analog input can still be sampled. */
    switch (SpringDisplacement_GetAdcState(now))
    {
        case DISP_ADC_SAMPLING: Put(7, STATUS_COL, "SAMPLING", GREEN); break;
        case DISP_ADC_WAITING:  Put(7, STATUS_COL, "WAIT", AMBER); break;
        case DISP_ADC_STALE:    Put(7, STATUS_COL, "STALE", AMBER); break;
        case DISP_ADC_FAILED:   Put(7, STATUS_COL, "ADC FAIL", RED); break;
    }
}

static void BusStatus(uint8_t bus, uint32_t now)
{
    uint8_t row = bus + 1U;
    MotorManager_BusStatus state;
    if (MotorManager_GetBusStatus(bus, &state) != MOTOR_MGR_ACCEPTED || !state.started)
    {
        Put(row, STATUS_COL, "NO INIT", RED);
        return;
    }
    if (!state.valid)
    {
        Put(row, STATUS_COL, "READ FAIL", RED);
        return;
    }

    /* The BSP counter is cumulative. Only updates indicate current traffic. */
    if (state.rx_count != bus_rx_count[bus])
    {
        bus_rx_count[bus] = state.rx_count;
        bus_rx_at[bus] = now;
        bus_rx_seen[bus] = true;
    }

    if (state.bus_off)
        Put(row, STATUS_COL, "BUS OFF", RED);
    else if (state.error_passive)
        Put(row, STATUS_COL, "PASSIVE", AMBER);
    else if (state.rx_error_count != 0U || state.tx_error_count != 0U)
        Put(row, STATUS_COL, "ERRORS", AMBER);
    else if (!bus_rx_seen[bus])
        Put(row, STATUS_COL, "NO RX", AMBER);
    else if ((uint32_t)(now - bus_rx_at[bus]) >= CAN_RX_STALE_MS)
        Put(row, STATUS_COL, "RX LOST", AMBER);
    else
        Put(row, STATUS_COL, "OK", GREEN);
}

static void UptimeRow(uint32_t now)
{
    /* Retain milliseconds between refreshes and handle the 32-bit HAL tick wrap. */
    uint32_t elapsed_seconds = (uint32_t)(now - uptime_tick) / 1000U;
    uptime_tick += elapsed_seconds * 1000U;
    uptime_seconds += elapsed_seconds;
    uint32_t hours = uptime_seconds / 3600U;
    uint32_t minutes = uptime_seconds / 60U % 60U;
    uint32_t seconds = uptime_seconds % 60U;

    Put(0, 5, "UP", MUTED);
    if (hours > 9999U)
    {
        Put(0, 8, "9999H+", WHITE);
        return;
    }

    char time[11];
    char *p = time;
    if (hours >= 1000U)
        *p++ = '0' + hours / 1000U;
    if (hours >= 100U)
        *p++ = '0' + hours / 100U % 10U;
    *p++ = '0' + hours / 10U % 10U;
    *p++ = '0' + hours % 10U;
    *p++ = ':';
    *p++ = '0' + minutes / 10U;
    *p++ = '0' + minutes % 10U;
    *p++ = ':';
    *p++ = '0' + seconds / 10U;
    *p++ = '0' + seconds % 10U;
    *p = '\0';
    Put(0, 8, time, WHITE);
}

static void Refresh(uint32_t now)
{
    for (uint8_t row = 0; row < ROW_COUNT; ++row)
        memset(rows[row].text, ' ', COL_COUNT);
    emergency = MotorManager_IsEmergencyStopped() != 0U;
    Put(0, 0, "H750", WHITE);
    UptimeRow(now);
    if (emergency)
        Put(0, 18, "E-STOP", WHITE);
    Put(1, 0, "CAN1", WHITE);
    Put(2, 0, "CAN2", WHITE);
    Put(3, 0, "IMU", WHITE);
    Put(4, 0, "STW8", WHITE);
    Put(5, 0, "C610 ID4", WHITE);
    Put(6, 0, "HKVL75 RS485", WHITE);
    Put(7, 0, "TR11 L/R ADC", WHITE);
    BusStatus(0U, now);
    BusStatus(1U, now);
    ImuStatus();
    StwStatus();
    bool c610_online = M2006App_IsOnline(now) != 0U;
    Put(5, STATUS_COL, c610_online ? "ONLINE" : "OFFLINE", c610_online ? GREEN : AMBER);
    ForceStatus(now);
    AdcStatus(now);
}

static void RenderLine(uint8_t line)
{
    uint8_t row = line / ROW_HEIGHT;
    uint8_t in_row = line % ROW_HEIGHT;
    uint16_t background = row == 0U ? (emergency ? 0xA188U : 0x31A6U) :
                          (row % 2U == 0U ? 0x1923U : 0x10A2U);
    for (unsigned x = 0; x < BSP_LCD_WIDTH; ++x)
    {
        pixels[2U * x] = (uint8_t)(background >> 8U);
        pixels[2U * x + 1U] = (uint8_t)background;
    }
    if (in_row >= 1U && in_row <= 7U)
    {
        for (uint8_t col = 0; col < COL_COUNT; ++col)
        {
            uint8_t bits = Glyph(rows[row].text[col], in_row - 1U);
            uint16_t color = rows[row].ink[col];
            unsigned x = 2U + 6U * col;
            for (uint8_t bit = 0x10U; bit != 0U; bit >>= 1U, ++x)
            {
                if (bits & bit)
                {
                    pixels[2U * x] = (uint8_t)(color >> 8U);
                    pixels[2U * x + 1U] = (uint8_t)color;
                }
            }
        }
    }
}

void LcdDashboard_Init(void)
{
    uint32_t now = HAL_GetTick();
    BSP_LCD_Init(now);
    uptime_tick = 0U;
    uptime_seconds = 0U;
    memset(bus_rx_count, 0, sizeof(bus_rx_count));
    memset(bus_rx_seen, 0, sizeof(bus_rx_seen));
    frame_at = now - REFRESH_MS;
    y = BSP_LCD_HEIGHT;
}

void LcdDashboard_Process(void)
{
    uint32_t now = HAL_GetTick();
    if (!BSP_LCD_Ready(now))
        return;
    if (y == BSP_LCD_HEIGHT)
    {
        if ((uint32_t)(now - frame_at) < REFRESH_MS)
            return;
        Refresh(now);
        frame_at = now;
        y = 0;
    }
    RenderLine(y);
    if (BSP_LCD_WriteLine(y, pixels))
        ++y;
}
