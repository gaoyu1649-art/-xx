// 主机测试。替换串口另一端，实际运行舵机协议、限位和遥控代码。
#include "xc.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef CS_PZ
const DjPz dj_pz[3] = {{4,1,1450,1550,1}, {3,3,1450,1550,2}, {2,2,1450,1550,2}};
#endif
UART_HandleTypeDef huart1;
static bool sd_an;
bool sd_yx(void) { return sd_an; }
static unsigned sj;
static int moshi[5], wz[5], du[5], fa[5], sl[5], dz[5][2], pin, zs, cuo;
static char bao[48];
static const char *hf;
enum { ZC, CUO_HAO, HUAI_BAO, DIU, FAN, YUE, KA, TX, SONG, JI, BUDING,
       HUI_SHENG, ZA_BAO, CHANG_BAO };

uint32_t HAL_GetTick(void) { return sj; }
void osDelay(unsigned ms) { sj += ms; if (cuo == JI && fa[4]) dj_jt = true; }
void vTaskSuspendAll(void) { zs++; }
int xTaskResumeAll(void) { assert(zs == 1); zs--; return 0; }
void HAL_GPIO_Init(void *p, GPIO_InitTypeDef *g) { (void)p; pin = g->Mode; }
int HAL_HalfDuplex_EnableTransmitter(UART_HandleTypeDef *p) { (void)p; return HAL_OK; }
int HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *p) { (void)p; return HAL_OK; }
int HAL_UART_Receive(UART_HandleTypeDef *p, uint8_t *s, uint16_t n, uint32_t wait)
{
    (void)p;
    assert(!zs && n == 1 && pin == GPIO_MODE_INPUT);
    if (*hf) { *s = (uint8_t)*hf++; return HAL_OK; }
    sj += wait;
    return HAL_ERROR;
}

int HAL_UART_Transmit(UART_HandleTypeDef *p, uint8_t *s, uint16_t n, uint32_t wait)
{
    (void)p; (void)wait;
    char ml[24];
    assert(zs && pin == GPIO_MODE_AF_OD && n < sizeof ml);
    memcpy(ml, s, n); ml[n] = 0;
    int bh = -1, z = 0, ms = 0;
    assert(sscanf(ml, "#%3d", &bh) == 1 && bh >= 0 && bh <= 254);
    hf = bao; bao[0] = 0;
    if (!strcmp(ml + 4, "PID!")) {
        assert(n == 8);
        if (bh == 43) hf = "#043PID!#042P!#043P!";
        if (bh == 44) hf = "#044PID!#043P!#044P1500!";
        if (bh == 254) hf = "#254P!";
        return HAL_OK;
    }
    if (bh > 4) {
        assert(!strcmp(ml + 4, "PVER!"));
        if (bh == 42) hf = "#042ZL-ZServo_AD_CBM V2.1.16ST extended version response!";
        return HAL_OK;
    }
    if (!strcmp(ml + 4, "PVER!")) {
        if (bh == 4) hf = "#004ZL-ZServo_AD_CBM V2.1.16ST!";
    } else if (!strcmp(ml + 4, "PMOD!")) {
        snprintf(bao, sizeof bao, bh == 4 ? "#%03dMOD%d!" : "#%03dPMOD%d!", bh, moshi[bh]);
    } else if (!strcmp(ml + 4, "PRAD!")) {
        du[bh]++;
        if (bh == 4 && cuo == CUO_HAO) hf = "#003P1500!";
        else if (bh == 4 && cuo == HUAI_BAO) hf = "#004P15z0!";
        else if (bh == 4 && cuo == DIU && fa[bh]) hf = "";
        else if (bh == 4 && cuo == HUI_SHENG) hf = "#004PRAD!#004P1500!";
        else if (bh == 4 && cuo == ZA_BAO)
            hf = "#004PRAD!#003P1400!#004P15z0!#004P0499!#004P1523!";
        else if (bh == 4 && cuo == CHANG_BAO)
            hf = "#004P12345678901234567890123456789012345678901234567890"
                 "12345678901234567890123456789012345678901234567890!#004P1517!";
        else {
            if (bh == 4 && cuo == BUDING && du[bh] == 2) wz[bh]++;
            snprintf(bao, sizeof bao, "x#%03dP%04d!", bh, wz[bh]);
        }
    } else if (!strcmp(ml + 4, "PDST!")) {
        hf = "";
    } else if (!strcmp(ml + 4, "PULK!")) {
        sl[bh]++;
        if (cuo != SONG) hf = "#OK!";
    } else {
        assert(n == 15 && sscanf(ml, "#%3dP%4dT%4d!", &bh, &z, &ms) == 3 && ms == 300);
        assert(z >= 1450 && z <= 1550 && fa[bh] < 2);
        dz[bh][fa[bh]++] = z;
        if (bh == 4 && cuo == TX) return HAL_ERROR;
        if (bh == 4 && cuo == FAN) wz[bh] -= 4;
        else if (bh == 4 && cuo == YUE) wz[bh] = 1551;
        else if (cuo != KA) wz[bh] = z;
    }
    return HAL_OK;
}

static void cz(int gz)
{
    cuo = gz; sj = 0; dj_jt = dj_wc = false;
    memset(du, 0, sizeof du); memset(fa, 0, sizeof fa); memset(sl, 0, sizeof sl);
    wz[4] = wz[3] = wz[2] = 1500;
    moshi[4] = 1; moshi[3] = 3; moshi[2] = 2;
}

static void cs_dj(void)
{
    cz(ZC);
    wz[4] = 1550; wz[3] = 1450;
    dj_cs();
    assert(dj_wc && !dj_jt);
#ifdef CS_PZ
    for (int i = 0; i < 3; i++) {
        int bh = dj_pz[i].bh;
        assert(dj_jg[i].zt == DJ_OK && fa[bh] == 2 && sl[bh] == 1);
        assert(dj_jg[i].dh == dj_jg[i].mb && dj_jg[i].fh == dj_jg[i].qs);
    }
    assert(dz[4][0] == 1543 && dz[4][1] == 1550);
    assert(dz[3][0] == 1472 && dz[3][1] == 1450);
    assert(dz[2][0] == 1514 && dz[2][1] == 1500);
    int guzhang[] = {DIU, FAN, YUE, KA, TX, SONG, JI};
    int zt[] = {DJ_WZ, DJ_FK, DJ_YJ, DJ_FK, DJ_FS, DJ_SL, DJ_JT};
    for (unsigned i = 0; i < sizeof guzhang / sizeof guzhang[0]; i++) {
        cz(guzhang[i]); dj_cs();
        assert(dj_jt && dj_wc && dj_jg[0].zt == zt[i]);
        assert(fa[4] == (guzhang[i] == SONG ? 2 : 1) && sl[4] == 1);
        assert(fa[3] == 0 && fa[2] == 0 && sl[3] == 0 && sl[2] == 0);
    }
    cz(BUDING); dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_BW);
    cz(ZC); wz[4] = 1449; dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_YJ);
    cz(ZC); moshi[4] = 2; dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_PZ);
    cz(ZC); dj_jt = true; dj_cs(); assert(!fa[4] && !fa[3] && !fa[2]);
    cz(ZC);
    dj_jg[0] = (DjJg){.zt=DJ_YD,.ms=1,.qs=1500,.mb=1520};
    assert(!fa_wz(0, 1500, 1520) && !fa_wz(0, 1500, 1800) && !fa_wz(3, 1500, 1500));
    assert(!fa[4]);
#else
    for (int i = 0; i < 3; i++) {
        int bh = dj_pz[i].bh;
        assert(dj_jg[i].zt == DJ_PZ && du[bh] == 1 && !fa[bh] && !sl[bh]);
    }
#endif
    cz(CUO_HAO); dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_WZ);
    cz(HUAI_BAO); dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_WZ);
    cz(ZC); moshi[4] = 5; dj_cs(); assert(!fa[4] && dj_jg[0].zt == DJ_MS);
}

static void cs_yk(void)
{
    cz(ZC);
    CarControl c = {0};
    RcStick s = {0};
    int z[4];
    Control_Accept(&c, &s, 0);
    s.keys = 1; Control_Accept(&c, &s, 5);
    assert(c.mode == CAR_STOP);
    dj_wc = true;
    Control_Accept(&c, &s, 10); assert(c.mode == CAR_STOP);
    s.keys = 0; Control_Accept(&c, &s, 15);
    s.keys = 1; s.x = 500; Control_Accept(&c, &s, 20); assert(c.mode == CAR_STOP);
    s.keys = 0; s.x = 0; Control_Accept(&c, &s, 25);
    s.keys = 1; Control_Accept(&c, &s, 30); assert(c.mode == CAR_DRIVE);
    s.keys = 0; s.y = 1000; Control_Accept(&c, &s, 35); yk_js(&c, z);
    for (int i = 0; i < 4; i++) assert(z[i] == YK_ZB_SX);
    c.stick.y = 250; yk_js(&c, z);
    for (int i = 0; i < 4; i++) assert(z[i] == YK_ZB_SX);
    c.stick.y = -1000; yk_js(&c, z);
    for (int i = 0; i < 4; i++) assert(z[i] == -YK_ZB_SX);
    s.y = 0; s.x = -1000; Control_Accept(&c, &s, 40); yk_js(&c, z);
    assert(z[0] == -LUN_ZB_SX && z[1] == LUN_ZB_SX && z[2] == LUN_ZB_SX && z[3] == -LUN_ZB_SX);
    c.stick.x = 1000; yk_js(&c, z);
    assert(z[0] == LUN_ZB_SX && z[1] == -LUN_ZB_SX && z[2] == -LUN_ZB_SX && z[3] == LUN_ZB_SX);
    s.x = 0; s.w = -1000; Control_Accept(&c, &s, 45); yk_js(&c, z);
    assert(z[0] == XZ_ZB_SX && z[1] == XZ_ZB_SX && z[2] == -XZ_ZB_SX && z[3] == -XZ_ZB_SX);
    c.stick.w = 1000; yk_js(&c,z);
    assert(z[0] == -XZ_ZB_SX && z[1] == -XZ_ZB_SX && z[2] == XZ_ZB_SX && z[3] == XZ_ZB_SX);
    c.stick = (RcStick){.x=-1000,.y=1000}; yk_js(&c,z);
    assert(z[0] == 0 && z[1] == YK_ZB_SX && z[2] == YK_ZB_SX && z[3] == 0);
    c.stick = (RcStick){.x=-333,.y=333};
    assert(yk_js(&c,z));
    assert(z[0] == 0 && z[1] == YK_ZB_SX/2 && z[2] == YK_ZB_SX/2 && z[3] == 0);
    c.stick = (RcStick){.x=111,.y=800};
    assert(yk_js(&c,z));
    for (int x = -1000; x <= 1000; x += 125)
        for (int y = -1000; y <= 1000; y += 125)
            for (int w = -1000; w <= 1000; w += 125) {
                c.stick.x = x; c.stick.y = y; c.stick.w = w;
                yk_js(&c, z);
                for (int i = 0; i < 4; i++) assert(abs(z[i]) <= 100);
            }
    Control_CheckLink(&c, 394); assert(c.connected);
    Control_CheckLink(&c, 395); yk_js(&c, z);
    for (int i = 0; i < 4; i++) assert(!z[i]);
    s = (RcStick){.keys=1}; Control_Accept(&c, &s, 411); assert(c.mode == CAR_STOP);
    s.keys = 0; Control_Accept(&c, &s, 422);
    s.keys = 1; Control_Accept(&c, &s, 428); assert(c.mode == CAR_DRIVE);
    s.keys = 9; Control_Accept(&c, &s, 435); assert(c.mode == CAR_STOP);
    dj_wc = false; Control_Accept(&c, &s, 440); assert(dj_jt);
    LunPz p[4] = {{4,2,-1,1},{2,3,1,-1},{1,4,-1,-1},{3,1,1,1}};
    assert(lun_jc(p));
    p[3].bm = 3; assert(!lun_jc(p)); p[3].bm = 1;
    p[2].sc = 2; assert(!lun_jc(p)); p[2].sc = 1;
    p[0].df = 0; assert(!lun_jc(p));
}

int main(void)
{
    cs_dj(); cs_yk();
    cz(ZA_BAO);
    assert(du_wz(4) == 1523);
    cz(CHANG_BAO);
    assert(du_wz(4) == 1517);
    cz(HUI_SHENG);
    assert(du_wz(4) == 1500);
    dj_tan();
    extern volatile int ck_tan[5][3];
    extern volatile bool ck_tan_wc;
    extern volatile uint8_t ck_tan_bm[32];
    extern volatile uint32_t ck_tan_jd;
    assert(ck_tan_wc && ck_tan[4][0] > 16 && ck_tan[4][1] == 1 && ck_tan[4][2] == 1500);
    assert(ck_tan_jd == 255 && ck_tan_bm[5] == ((1u << 2) | (1u << 3)));
    assert(ck_tan_bm[31] == (1u << 6));
    assert(!fa[4] && !fa[3] && !fa[2]);
    cz(ZC); dj_wc = true; sd_an = true;
    dj_sd(0,1);
#ifdef CS_PZ
    assert(fa[4] == 1 && dz[4][0] == 1507 && sl[4] == 1);
    sd_an = false; dj_sd(0,1); assert(fa[4] == 1);
    sd_an = true; wz[4] = 1549; dj_sd(0,1); assert(fa[4] == 1);
#else
    assert(!fa[4] && dj_jg[0].zt == DJ_PZ);
    dj_biao(0); wz[4] = 1530; dj_biao(0);
    assert(!fa[4] && sd_fw(0)->xd == 1500 && sd_fw(0)->sd == 1530);
    dj_sd(0,1); assert(!fa[4]);
    dj_sd(0,-1); assert(fa[4] == 1 && dz[4][0] == 1523);
#endif
    puts("servo and remote checks passed");
    return 0;
}
