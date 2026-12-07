#include "rc_rx.h"
#include <string.h>

enum { HEADER_0 = 0xAA, HEADER_1 = 0x55, STICK_CMD = 0x01, STICK_SIZE = 9 };

static uint8_t crc8(const uint8_t *bytes, unsigned length)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            unsigned polynomial = (crc & 0x80u) ? 0x07u : 0u;
            crc = (uint8_t)(((unsigned)crc << 1) ^ polynomial);
        }
    }
    return crc;
}

static int16_t signed_le16(const uint8_t *bytes)
{
    int32_t value = bytes[0] + (int32_t)bytes[1] * 256;
    if (value >= 32768) {
        value -= 65536;
    }
    return (int16_t)value;
}

static bool axis_valid(int16_t axis)
{
    return axis >= -1000 && axis <= 1000;
}

static void discard(RcRx *rx, uint8_t count)
{
    rx->used = (uint8_t)(rx->used - count);
    memmove(rx->frame, rx->frame + count, rx->used);
}

static bool save_stick(RcRx *rx, uint32_t now_ms)
{
    const uint8_t *data = rx->frame + 4;
    RcStick stick = {
        signed_le16(data), signed_le16(data + 2),
        signed_le16(data + 4), signed_le16(data + 6), data[8]
    };
    if (!axis_valid(stick.x) || !axis_valid(stick.y) ||
        !axis_valid(stick.w) || !axis_valid(stick.s)) {
        return false;
    }

    rx->latest = stick;
    rx->last_stick_ms = now_ms;
    rx->fresh = true;
    return true;
}

bool RcRx_Push(RcRx *rx, uint8_t byte, uint32_t now_ms)
{
    bool accepted = false;
    rx->frame[rx->used++] = byte;

    /* 每次返回时只可能保留不完整的帧，下一字节总有空间。 */
    while (rx->used != 0) {
        if (rx->frame[0] != HEADER_0 ||
            (rx->used >= 2 && rx->frame[1] != HEADER_1)) {
            discard(rx, 1);
            continue;
        }

        if (rx->used < 3) {
            break;
        }

        uint8_t length = rx->frame[2];
        if (length > sizeof rx->frame - 5u) {
            discard(rx, 1);
            continue;
        }

        uint8_t frame_size = (uint8_t)(5u + length);
        if (rx->used < frame_size) {
            break;
        }

        /* 出错时逐字节重新找帧头，保留后面可能已收到的半帧。 */
        if (crc8(rx->frame + 2, length + 2u) != rx->frame[frame_size - 1u]) {
            discard(rx, 1);
            continue;
        }

        if (rx->frame[3] == STICK_CMD && length == STICK_SIZE) {
            if (save_stick(rx, now_ms)) {
                accepted = true;
            }
        }
        discard(rx, frame_size);
    }
    return accepted;
}

bool RcRx_Read(RcRx *rx, uint32_t now_ms, uint32_t timeout_ms, RcStick *output)
{
    if (rx->fresh && (uint32_t)(now_ms - rx->last_stick_ms) < timeout_ms) {
        *output = rx->latest;
        return true;
    }

    rx->fresh = false;
    *output = (RcStick){0};
    return false;
}
