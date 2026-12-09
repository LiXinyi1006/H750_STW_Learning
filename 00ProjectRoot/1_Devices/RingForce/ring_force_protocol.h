#ifndef RING_FORCE_PROTOCOL_H
#define RING_FORCE_PROTOCOL_H

#include <stdint.h>

#define RING_FORCE_REQUEST_LEN 8U
#define RING_FORCE_REPLY_LEN 13U

typedef enum
{
    RING_REPLY_OK,
    RING_REPLY_BAD_FRAME,
    RING_REPLY_BAD_CRC,
    RING_REPLY_EXCEPTION
} RingForce_Reply;

void RingForce_BuildRequest(uint8_t request[RING_FORCE_REQUEST_LEN]);
RingForce_Reply RingForce_Decode(const uint8_t *frame, uint8_t length,
                               int32_t raw[2], uint8_t *exception);

#endif
