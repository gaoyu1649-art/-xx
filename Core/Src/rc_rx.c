#include "rc_rx.h"
#include <string.h>

#define HEADER_0 0xAA
#define HEADER_1 0x55
#define STICK_CMD 0x01
#define STICK_SIZE 9

static int16_t signed_le16(const uint8_t *bytes)
{
    int32_t value = bytes[0] + (int32_t)bytes[1] * 256;
    if(value>=32768)
        value = value - 65536;
    return (int16_t)value;
}

static bool axis_valid(int16_t axis)
{
    if(axis>=-1000 && axis<=1000) return true;
    else return false;
}

static uint8_t crc8(const uint8_t *bytes, unsigned length)
{
    uint8_t crc=0;
    unsigned i=0;
    while(i<length)
    {
        crc ^= bytes[i];
        for(unsigned bit=0;bit<8;bit++)
        {
            unsigned polynomial=0u;
            if((crc & 0x80u)!=0u) polynomial=0x07u;
            crc=(uint8_t)(((unsigned)crc<<1)^polynomial);
        }
        i++;
    }
    return crc;
}

static void discard(RcRx *rx, uint8_t count)
{
    rx->used=(uint8_t)(rx->used-count);
    memmove(rx->frame, rx->frame+count, rx->used);
}

static bool save_stick(RcRx *rx, uint32_t now_ms)
{
    const uint8_t *data = rx->frame + 4;
    RcStick stick;
    stick.x = signed_le16(data);
    stick.y = signed_le16(data+2);
    stick.w = signed_le16(data+4);
    stick.s = signed_le16(data+6);
    stick.keys = data[8];

    if(axis_valid(stick.x)==false) return false;
    if(axis_valid(stick.y)==false) return false;
    if(axis_valid(stick.w)==false) return false;
    if(axis_valid(stick.s)==false) return false;

    rx->latest=stick;
    rx->last_stick_ms=now_ms;
    rx->fresh=true;
    return true;
}

bool RcRx_Push(RcRx *rx, uint8_t byte, uint32_t now_ms)
{
    bool accepted=false;
    rx->frame[rx->used]=byte;
    rx->used++;

    while(rx->used!=0)
    {
        uint8_t length;
        uint8_t frame_size;

        if(rx->frame[0]!=HEADER_0)
        {
            discard(rx,1);
            continue;
        }
        if(rx->used>=2)
        {
            if(rx->frame[1]!=HEADER_1)
            {
                discard(rx,1);
                continue;
            }
        }
        if(rx->used<3) break;

        length=rx->frame[2];
        if(length > sizeof(rx->frame)-5u)
        {
            discard(rx,1);
            continue;
        }

        frame_size=(uint8_t)(5u+length);
        if(rx->used<frame_size) break;

        if(crc8(rx->frame+2, length+2u) != rx->frame[frame_size-1u])
        {
            discard(rx,1);
            continue;
        }

        if(rx->frame[3]==STICK_CMD)
        {
            if(length==STICK_SIZE)
            {
                if(save_stick(rx,now_ms)==true)
                    accepted=true;
            }
        }
        discard(rx,frame_size);
    }
    return accepted;
}

bool RcRx_Read(RcRx *rx, uint32_t now_ms, uint32_t timeout_ms, RcStick *output)
{
    if(rx->fresh==true)
    {
        if((uint32_t)(now_ms - rx->last_stick_ms) < timeout_ms)
        {
            *output = rx->latest;
            return true;
        }
    }
    rx->fresh=false;
    memset(output,0,sizeof(*output));
    return false;
}
