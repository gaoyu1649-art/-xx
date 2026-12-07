#include "xc.h"
#include "tim.h"
#include "comp_PID.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static TestTim ji[9];
TIM_HandleTypeDef htim1={&ji[1]}, htim2={&ji[2]}, htim3={&ji[3]}, htim4={&ji[4]}, htim5={&ji[5]}, htim8={&ji[8]};
const LunPz lun_pz[4] = {{4,2,-1,1},{1,4,1,-1},{2,1,-1,-1},{3,3,1,1}};
volatile bool dj_wc, dj_jt;
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t c) { assert((t == &htim2 || t == &htim8) && c <= 12); return HAL_OK; }
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t, uint32_t c) { assert(t != &htim2 && t != &htim8 && c == TIM_CHANNEL_ALL); return HAL_OK; }

// 新板每组双路 PWM 只有一路可出波。
static int dian(int i)
{
    const int tim[] = {8,8,2,2};
    const int ch[] = {2,0,2,0};
    int a = ji[tim[i]].ccr[ch[i]];
    int b = ji[tim[i]].ccr[ch[i]+1];
    assert(!a || !b);
    return a-b;
}

extern volatile int lun_rpm[4], target_rpm[4], pid_gz;
extern volatile struct { int n, sj, yg, zb[4], js[4]; } yd_jl[4], hy_jl[2];
extern volatile int yd_mb[6][4], yd_gz[4];

static void jl_cs(void)
{
    CarControl c = {.mode=CAR_DRIVE, .connected=true};
    pid_ting = false;
    c.stick.y = 600;
    for (int i = 0; i < 4; i++) {
        lun_js[i] = 5 + i;
        lun_zb[lun_pz[i].sc - 1] = 47 * lun_pz[i].df;
        target_rpm[i] = 40;
    }
    for (int i = 0; i < 31; i++) yd_ji(&c,10);
    c.stick.y = 0;
    yd_ji(&c,10);
    assert(yd_jl[1].sj == 310 && yd_jl[1].js[3] == 248 && yd_jl[1].zb[0] == 47);
    assert(yd_mb[3][0] == 40 && !yd_gz[1]);
    c.stick.y = 600;
    yd_ji(&c,10);
    c.stick.y = 0;
    yd_ji(&c,10);
    assert(yd_jl[1].sj == 310);
    c.stick.w = -600;
    yd_ji(&c,10);
    pid_ting = true;
    pid_gz = 3;
    yd_ji(&c,10);
    assert(yd_jl[2].sj == 10 && yd_gz[2] == 3 && !hy_jl[0].n);
}

static void pid_cs(void)
{
    float jf10 = 0, jf20 = 0, jf_top = 0;
    for (int i = 0; i < 40; i++) pid_bu(&jf10, 25, 10, -20, 20, true, false);
    for (int i = 0; i < 20; i++) pid_bu(&jf20, 25, 20, -20, 20, true, false);
    assert(fabsf(jf10 - jf20) < 0.001f && fabsf(jf10 - 4.5f) < 0.001f);
    for (int i = 0; i < 100; i++) assert(pid_bu(&jf_top, 80, 10, -20, 6, true, false) == 6);
    assert(jf_top == 0 && pid_bu(&jf_top, 0, 10, -20, 6, true, false) == 0);
    pid_bu(&jf_top, 25, 20, -20, 12, false, false);
    assert(jf_top == 0);
    float jf_hy = 0;
    int bu = 0;
    for (int i = 0; i < 100; i++) bu = pid_bu(&jf_hy, -37, 10, -42, 6, true, true);
    assert(bu <= -35 && jf_hy == -30);
    for (int i = 0; i < 250; i++) pid_bu(&jf_hy, 36, 10, -42, 6, false, true);
    assert(jf_hy == 0);
    float jf_px = 0, jf_xj = 0;
    assert(pid_bu(&jf_px, 30, 10, -20, 12, false, false) <
           pid_bu(&jf_xj, 30, 10, -42, 12, false, true));
    int bc[4], zb[4] = {0};
    lun_js[0] = 106;
    lun_pid(zb, bc, 20, CAR_STOP);
    assert(lun_rpm[0] == 299);
    lun_js[0] = 53;
    lun_pid(zb, bc, 10, CAR_STOP);
    assert(lun_rpm[0] == 299);

    for (int i = 0; i < 4; i++) {
        lun_zb[lun_pz[i].sc - 1] = 30 * lun_pz[i].df;
        lun_js[i] = 0;
    }
    int qibu[4] = {24,24,24,24};
    lun_pid(qibu, bc, 10, CAR_DRIVE);
    lun_pid(qibu, bc, 10, CAR_DRIVE);
    for (int i = 0; i < 4; i++)
        assert(dp_zx_jb(qibu[i]*lun_pz[i].df) + bc[i] == ZX_ZB_SX);
    lun_pid(zb, bc, 10, CAR_STOP);

    for (int i = 0; i < 4; i++) {
        lun_zb[lun_pz[i].sc - 1] = -30 * lun_pz[i].df;
        lun_js[i] = -8;
    }
    for (int j = 0; j < 46; j++) {
        int mb[4] = {-20,-20,-20,-20};
        lun_js[0] = j < 35 ? 8 : -8;
        lun_pid(mb, bc, 10, CAR_DRIVE);
        assert(!pid_ting);
    }
    lun_pid(zb, bc, 10, CAR_STOP);
    lun_js[0] = 8;
    for (int j = 0; j < 46; j++) {
        int mb[4] = {-20,-20,-20,-20};
        lun_pid(mb, bc, 10, CAR_DRIVE);
    }
    assert(pid_ting && pid_gz == 5);
    lun_pid(zb, bc, 10, CAR_STOP);

    for (int i = 0; i < 4; i++) {
        lun_zb[lun_pz[i].sc - 1] = 30 * lun_pz[i].df;
        lun_js[i] = 8;
    }
    lun_js[2] = 0;
    for (int j = 0; j < 90; j++) {
        int mb[4] = {20,20,20,20};
        lun_pid(mb, bc, 10, CAR_DRIVE);
        if (j >= 85) for (int i = 0; i < 4; i++) assert(!mb[i] && !bc[i]);
    }
    assert(pid_gz == 3);
    lun_pid(zb, bc, 10, CAR_STOP);
    lun_js[2] = 8; lun_js[1] = -10;
    for (int j = 0; j < 33; j++) {
        int mb[4] = {20,20,20,20};
        lun_pid(mb, bc, 10, CAR_AUTO);
        if (j >= 30) for (int i = 0; i < 4; i++) assert(!mb[i] && !bc[i]);
    }
    assert(pid_gz == 6);
    lun_pid(zb, bc, 10, CAR_STOP);
    const int fx[4] = {1,-1,-1,1};
    for (int i = 0; i < 4; i++) {
        lun_zb[lun_pz[i].sc - 1] = 35 * lun_pz[i].df * fx[i];
        lun_js[i] = (i == 0 ? 4 : 22) * fx[i];
    }
    for (int j = 0; j < 18; j++) {
        int mb[4] = {40,-40,-40,40};
        lun_pid(mb, bc, 10, CAR_DRIVE);
        assert(mb[0] == 40);
    }
    assert(target_rpm[0] < 60 && target_rpm[0] > 20);
    assert(target_rpm[0] == -target_rpm[1] && bc[0] > 0 && bc[1] < -20);
}

static void tb_cs(void)
{
    const int js[3][4] = {{13,12,14,15},{-16,-17,-10,-10},{11,-13,-11,13}};
    const int zb[3][4] = {{ZX_ZB_SX,ZX_ZB_SX,35,28},{-42,-39,-ZX_ZB_SX,-ZX_ZB_SX},{LUN_ZB_SX,-38,-LUN_ZB_SX,34}};
    int bc[4];
    for (int k = 0; k < 3; k++) {
        lun_pid((int[]){0,0,0,0}, bc, 10, CAR_STOP);
        for (int i = 0; i < 4; i++) {
            lun_js[i] = js[k][i];
            lun_zb[lun_pz[i].sc - 1] = zb[k][i] * lun_pz[i].df;
        }
        for (int j = 0; j < 35; j++) {
            int mb[4];
            for (int i = 0; i < 4; i++) mb[i] = js[k][i] > 0 ? 23 : -23;
            lun_pid(mb, bc, 10, CAR_DRIVE);
            assert(!pid_ting);
        }
        if (k == 0) {
            assert(target_rpm[0] >= 70 && target_rpm[0] <= 77);
            assert(bc[1] > 0 && bc[3] < 0);
        } else if (k == 1) {
            assert(target_rpm[0] <= -59 && target_rpm[0] >= -65);
            assert(bc[0] < 0 && bc[2] > 0);
        } else {
            assert(target_rpm[0] >= 63 && target_rpm[0] <= 70);
            assert(bc[0] > 0 && bc[3] < 0);
        }
    }
}

static void xj_cs(void)
{
    const int js[4] = {-3, -4, -9, -9};
    int bc[4];
    lun_pid((int[]){0,0,0,0}, bc, 10, CAR_STOP);
    for (int i = 0; i < 4; i++) {
        lun_js[i] = js[i];
        lun_zb[lun_pz[i].sc - 1] = -(i == 0 ? 60 : 20) * lun_pz[i].df;
    }
    for (int j = 0; j < 35; j++) {
        int mb[4] = {-6, -6, -12, -12};
        lun_pid(mb, bc, 10, CAR_AUTO);
        assert(!pid_ting);
    }
    assert(target_rpm[0] == target_rpm[1] && target_rpm[2] == target_rpm[3]);
    assert(target_rpm[0] <= -15 && target_rpm[0] >= -20);
    assert(target_rpm[2] == 2 * target_rpm[0] || target_rpm[2] == 2 * target_rpm[0] - 1);
    assert(bc[2] < 0 && bc[3] < 0);
}

int main(void)
{
    const int bc[4] = {0};
    ji[1].cnt = 2; ji[3].cnt = 65534;
    assert(dp_cs());
    for (int i = 0; i < 4; i++) assert(!dian(i));
    ji[1].cnt = 65534; ji[3].cnt = 3;
    ji[5].cnt = 12; ji[4].cnt = 9;
    dp_du();
    dp_xie((int[]){17,40,-13,-11}, bc);
    assert(dian(0)==6 && dian(1)==6 && dian(2)==-6 && dian(3)==-6);
    assert(lun_js[0]==5 && lun_js[1]==-9 && lun_js[2]==4 && lun_js[3]==12);
    for (int i = 0; i < 30; i++) dp_xie((int[]){17,40,-13,-11}, bc);
    assert(dian(0)==54 && dian(1)==46 && dian(2)==-45 && dian(3)==-48);
    for (int i = 0; i < 3; i++) dp_xie((int[]){17,40,-13,-11}, (int[]){0,6,0,0});
    assert(dian(0)==60);
    dp_du();
    dp_xie((int[]){-17,-40,13,11}, bc);
    for (int i = 0; i < 4; i++) assert(!dian(i) && !lun_js[i]);
    for (int i = 0; i < 30; i++) dp_xie((int[]){-17,-40,13,11}, bc);
    assert(dian(0)==-54 && dian(1)==-46 && dian(2)==45 && dian(3)==48);
    for (int i = 0; i < 3; i++) dp_xie((int[]){-17,-40,13,11}, (int[]){0,6,0,0});
    assert(dian(0)==-60);
    dp_xie((int[]){0,0,0,0}, bc);
    for (int i = 0; i < 4; i++) assert(!dian(i));
    dp_xie((int[]){-40,40,40,-40}, bc);
    for (int i = 0; i < 4; i++) assert(abs(dian(i)) == YPY_QB);
    dp_xie((int[]){40,-40,-40,40}, bc);
    for (int i = 0; i < 4; i++) assert(!dian(i));
    dp_xie((int[]){40,-40,-40,40}, bc);
    for (int i = 0; i < 4; i++) assert(abs(dian(i)) == ZPY_QB);
    for (int i = 0; i < 24; i++) dp_xie((int[]){40,-40,-40,40}, (int[]){20,-25,44,0});
    int sx;
    int hy_jb = dp_jb(-40,true,&sx);
    assert(dian(0)==-(hy_jb-25) && dian(1)==sx && dian(2)==dp_jb(40,true,&sx) && dian(3)==-sx);
    dp_xie((int[]){0,0,0,0}, bc);
    for (int i=0; i<15; i++) dp_kh((int[]){100,-100,-100,100});
    assert(dian(0)==-YK_ZB_SX && dian(1)==YK_ZB_SX && dian(2)==YK_ZB_SX && dian(3)==-YK_ZB_SX);
    dp_kh((int[]){-100,100,100,-100});
    for (int i = 0; i < 4; i++) assert(!dian(i));
    for (int i=0; i<15; i++) dp_kh((int[]){-100,100,20,-100});
    assert(dian(0)==YK_ZB_SX && dian(1)==-20 && dian(2)==-YK_ZB_SX && dian(3)==YK_ZB_SX);
    dp_kh((int[]){0,0,0,0});
    for (int i = 0; i < 4; i++) assert(!dian(i));
    for (int i=0; i<15; i++) dp_kh((int[]){100,100,-100,-100});
    assert(dian(0)==XZ_ZB_SX && dian(1)==XZ_ZB_SX && dian(2)==-XZ_ZB_SX && dian(3)==-XZ_ZB_SX);
    dp_kh((int[]){-100,-100,100,100});
    for (int i = 0; i < 4; i++) assert(!dian(i));
    for (int i=0; i<15; i++) dp_kh((int[]){-100,-100,100,100});
    assert(dian(0)==-XZ_ZB_SX && dian(1)==-XZ_ZB_SX && dian(2)==XZ_ZB_SX && dian(3)==XZ_ZB_SX);
    dp_kh((int[]){0,0,0,0});
    dp_zx((int[]){26,26,26,26}, bc);
    for (int i=0; i<4; i++) assert(abs(dian(i))==ZPY_QB);
    dp_zx((int[]){-26,-26,-26,-26}, bc);
    for (int i=0; i<4; i++) assert(!dian(i));
    dp_zx((int[]){-26,-26,-26,-26}, bc);
    for (int i=0; i<4; i++) assert(abs(dian(i))==YPY_QB);
    dp_zx((int[]){0,0,0,0}, bc);
    for (int i=0; i<15; i++) dp_zx((int[]){26,26,26,26}, (int[]){50,50,50,50});
    for (int i=0; i<4; i++)
        assert(dian(lun_pz[i].sc-1)==ZX_ZB_SX*lun_pz[i].df);
    dp_zx((int[]){0,0,0,0}, bc);
    for (int i=0; i<4; i++) assert(!dian(i));
    pid_cs();
    tb_cs();
    xj_cs();
    jl_cs();
    puts("wheel mapping, sign, PWM and encoder checks passed");
    return 0;
}
