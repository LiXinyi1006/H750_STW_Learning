#ifndef HKVL75_H
#define HKVL75_H

#include <stdbool.h>
#include <stdint.h>

#define HKVL75_CHANNELS 6U
#define HKVL75_FRAME_SIZE 28U

typedef struct {
    uint8_t frame[HKVL75_FRAME_SIZE];
    uint8_t length;
    uint32_t bad_crc;
    uint32_t bad_value;
} Hkvl75Decoder;

/* 一次接收一个字节。成功时按 Fx/Fy/Fz/Mx/My/Mz 顺序更新全部六轴。 */
bool Hkvl75_Push(Hkvl75Decoder *decoder, uint8_t byte, float values[HKVL75_CHANNELS]);

#endif
