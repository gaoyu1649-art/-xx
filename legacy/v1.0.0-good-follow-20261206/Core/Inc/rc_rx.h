#ifndef RC_RX_H
#define RC_RX_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t x, y, w, s;
    uint8_t keys;
} RcStick;

typedef struct {
    uint8_t frame[21];  /* 帧头2 + LEN1 + CMD1 + DATA最多16 + CRC1 */
    uint8_t used;
    bool fresh;
    uint32_t last_stick_ms;
    RcStick latest;
} RcRx;

/* 在同一个主循环操作。初始化：RcRx receiver = {0}; */
bool RcRx_Push(RcRx *rx, uint8_t byte, uint32_t now_ms);

/* timeout_ms 应大于零。没有新鲜摇杆帧时清零输出并返回 false。 */
bool RcRx_Read(RcRx *rx, uint32_t now_ms, uint32_t timeout_ms, RcStick *output);

#endif
