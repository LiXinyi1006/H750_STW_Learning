#include "hkvl75.h"
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4U, "HKVL-75 requires binary32 floats");

static uint16_t Crc16(const uint8_t *bytes, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8U; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1U) ? 0xA001U : 0U));
    }
    return crc;
}

/* 坏帧后保留可能的下一个帧头，避免为了重新同步而丢掉已收到的好帧。 */
static void Resync(Hkvl75Decoder *decoder)
{
    size_t start = 1U;
    while (start + 1U < HKVL75_FRAME_SIZE &&
           !(decoder->frame[start] == 0x53U && decoder->frame[start + 1U] == 0x54U))
        ++start;
    if (start == HKVL75_FRAME_SIZE - 1U && decoder->frame[start] != 0x53U)
        ++start;
    decoder->length = (uint8_t)(HKVL75_FRAME_SIZE - start);
    memmove(decoder->frame, decoder->frame + start, decoder->length);
}

bool Hkvl75_Push(Hkvl75Decoder *decoder, uint8_t byte, float values[HKVL75_CHANNELS])
{
    if (decoder->length == 0U && byte != 0x53U)
        return false;
    if (decoder->length == 1U && byte != 0x54U)
    {
        decoder->length = byte == 0x53U ? 1U : 0U;
        return false;
    }
    decoder->frame[decoder->length++] = byte;
    if (decoder->length != HKVL75_FRAME_SIZE)
        return false;

    /* Ver. 1.1 §4.3：CRC覆盖帧头和24字节数据，帧尾按低字节、高字节存放。 */
    const uint8_t *frame = decoder->frame;
    uint16_t expected = (uint16_t)(frame[26] | ((uint16_t)frame[27] << 8));
    if (Crc16(frame, 26U) != expected)
    {
        ++decoder->bad_crc;
        Resync(decoder);
        return false;
    }
    decoder->length = 0U;
    float decoded[HKVL75_CHANNELS];
    for (size_t i = 0; i < HKVL75_CHANNELS; ++i)
    {
        const uint8_t *p = frame + 2U + 4U * i;
        uint32_t bits = p[0] | ((uint32_t)p[1] << 8) |
                        ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        if ((bits & UINT32_C(0x7F800000)) == UINT32_C(0x7F800000))
        {
            ++decoder->bad_value;
            return false;
        }
        memcpy(&decoded[i], &bits, sizeof(bits));
    }
    memcpy(values, decoded, sizeof(decoded));
    return true;
}
