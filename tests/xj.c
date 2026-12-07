#include "xc.h"
#include "comp_grayscale.h"
#include <assert.h>
#include <stdio.h>

static uint8_t xian;
volatile bool dj_wc = true, dj_jt;
extern volatile uint8_t Gray_Raw, gray_white;
extern volatile uint8_t gray_cal;
uint8_t Board_Gray_GetState(void) { return xian; }

int main(void)
{
    int z[4] = {0};
    CarControl c = {.connected=true, .mode=CAR_STOP};
    for (int i=0;i<5;i++) GrayState_Detect(&c,0,z);
    c.stick.keys = 64;
    GrayState_Detect(&c,0,z); assert(gray_cal == 1 && gray_white == 0);
    c.stick.keys = 0;
    GrayState_Detect(&c,0,z);
    c.stick.keys = 64;
    GrayState_Detect(&c,0,z); assert(gray_cal == 3);
    c.stick.keys = 0;
    xian = 4;
    for (int i=0;i<5;i++) GrayState_Detect(&c,0,z);
    c.stick.keys = 64;
    GrayState_Detect(&c,0,z); assert(gray_cal == 2);
    c.stick.keys = 0;
    xian = 0;
    RcStick s = {.keys=16};
    Control_Accept(&c,&s,0);
    assert(c.mode == CAR_AUTO);
    GrayState_Detect(&c,0,z);
    assert(!z[0] && !z[2]);
    xian = 4;
    for (unsigned t=10; t<=50; t+=10) GrayState_Detect(&c,t,z);
    assert(z[0] < 0 && z[0] == z[1] && z[0] == z[2] && z[2] == z[3]);
    xian = 8;
    GrayState_Detect(&c,60,z);
    assert(z[0] == z[1] && z[2] == z[3] && z[0] > z[2]);
    assert(z[0] <= -3 && z[2] <= -3);
    xian = 1;
    GrayState_Detect(&c,65,z);
    assert(z[0] == z[1] && z[2] == z[3] && z[0] < z[2]);
    assert(z[0] <= -3 && z[2] <= -3);
    xian = 0;
    GrayState_Detect(&c,70,z);
    GrayState_Detect(&c,120,z);
    assert(z[0] == z[1] && z[2] == z[3] && z[0] == -z[2] && z[0] != 0);
    GrayState_Detect(&c,1300,z);
    assert(!z[0] && !z[2]);
    xian = 4;
    for (unsigned t=1310; t<=1330; t+=10) GrayState_Detect(&c,t,z);
    assert(z[0] == z[2] && z[0] < 0);
    system = Stop;
    GrayState_Detect(&c,1340,z);
    assert(!z[0] && !z[1] && !z[2] && !z[3]);
    system = Active;
    for (unsigned t=1350; t<=1370; t+=10) GrayState_Detect(&c,t,z);
    assert(z[0] == z[2] && z[0] < 0);
    s.keys = 8;
    Control_Accept(&c,&s,1370);
    assert(c.mode == CAR_STOP);
    puts("line follow, search timeout, stop and differential steering checks passed");
    return 0;
}
