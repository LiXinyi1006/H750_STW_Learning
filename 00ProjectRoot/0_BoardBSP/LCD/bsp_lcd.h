#ifndef BSP_LCD_H
#define BSP_LCD_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_LCD_WIDTH   160U
#define BSP_LCD_HEIGHT   80U

typedef enum
{
    BSP_LCD_INITIALIZING,
    BSP_LCD_DRAWING,
    BSP_LCD_FRAME_SENT,
    BSP_LCD_SPI_INIT_FAILED,
    BSP_LCD_SPI_TX_FAILED
} BSP_LCD_State;

typedef struct
{
    BSP_LCD_State state;
    uint8_t command;
    bool data_phase;
    uint8_t hal_status;
    uint32_t hal_error;
} BSP_LCD_Status;

void BSP_LCD_Init(uint32_t now);
/* Advance power-up by one command when its wait time has elapsed. */
bool BSP_LCD_Ready(uint32_t now);
/* Pixels are RGB565 in wire byte order (high byte first). One scanline at most. */
bool BSP_LCD_WriteLine(uint8_t y, const uint8_t pixels[2U * BSP_LCD_WIDTH]);
/* Reports transmitter state. Frame sent means SPI completed on the MCU. */
BSP_LCD_Status BSP_LCD_GetStatus(void);

#endif
