#include "ring_force_protocol.h"

#define STATION_ADDRESS 0x01U
#define READ_HOLDING_REGISTERS 0x03U
#define EXCEPTION_FLAG 0x80U
#define EXCEPTION_REPLY_LEN 5U

static uint16_t Crc16(const uint8_t *bytes, uint8_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0U; i < length; ++i)
    {
        crc ^= bytes[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            uint16_t mask = (crc & 1U) != 0U ? 0xA001U : 0U;
            crc = (uint16_t)((crc >> 1U) ^ mask);
        }
    }
    return crc;
}

void RingForce_BuildRequest(uint8_t request[RING_FORCE_REQUEST_LEN])
{
    request[0] = STATION_ADDRESS;
    request[1] = READ_HOLDING_REGISTERS;
    request[2] = 0U;
    request[3] = 0U;
    request[4] = 0U;
    request[5] = 4U; /* 寄存器 0~3，一次读取两个通道。 */
    uint16_t crc = Crc16(request, 6U);
    request[6] = (uint8_t)crc;
    request[7] = (uint8_t)(crc >> 8U);
}

static int32_t DecodeChannel(const uint8_t *bytes)
{
    /* 每个寄存器高字节先发，每对寄存器的低字在前。原始值是有符号 32 位。 */
    uint32_t low_word = ((uint32_t)bytes[0] << 8U) | bytes[1];
    uint32_t high_word = ((uint32_t)bytes[2] << 8U) | bytes[3];
    uint32_t bits = (high_word << 16U) | low_word;
    if (bits <= (uint32_t)INT32_MAX)
    {
        return (int32_t)bits;
    }
    return -1 - (int32_t)(UINT32_MAX - bits);
}

RingForce_Reply RingForce_Decode(const uint8_t *frame, uint8_t length,
                               int32_t raw[2], uint8_t *exception)
{
    if (length != RING_FORCE_REPLY_LEN && length != EXCEPTION_REPLY_LEN)
    {
        return RING_REPLY_BAD_FRAME;
    }
    uint16_t crc = Crc16(frame, (uint8_t)(length - 2U));
    if (frame[length - 2U] != (uint8_t)crc ||
        frame[length - 1U] != (uint8_t)(crc >> 8U))
    {
        return RING_REPLY_BAD_CRC;
    }
    if (frame[0] != STATION_ADDRESS)
    {
        return RING_REPLY_BAD_FRAME;
    }
    if (length == EXCEPTION_REPLY_LEN && frame[1] == (READ_HOLDING_REGISTERS | EXCEPTION_FLAG))
    {
        *exception = frame[2];
        return RING_REPLY_EXCEPTION;
    }
    if (length != RING_FORCE_REPLY_LEN || frame[1] != READ_HOLDING_REGISTERS || frame[2] != 8U)
    {
        return RING_REPLY_BAD_FRAME;
    }
    raw[0] = DecodeChannel(&frame[3]);
    raw[1] = DecodeChannel(&frame[7]);
    return RING_REPLY_OK;
}
