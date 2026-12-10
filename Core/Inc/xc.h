#ifndef XC_H
#define XC_H
#include "car_control.h"

#define ZPY_QB 80 // 左平移起步
#define YPY_QB 80 // 右平移起步
#define LUN_ZB_SX 95
#define YK_ZB_SX 75
#define XZ_ZB_SX 75
#define ZX_ZB_SX 85
#define YAW_FX 1       // 角度环方向(1或-1,越修越歪就取反)
#define YAW_KP 1.2f    // 角度环比例(每偏1度补多少%占空比)
#define YAW_KD 0.08f   // 角度环阻尼(抑制摇头)
#define YAW_SQ 0.5f    // 角度死区(度)
#define YAW_SX 18      // 角度环最大修正占空比(%)

typedef struct {
    int bh,ms,xd,sd,jd;
} DjPz;

typedef struct {
    int sc,bm,df,bf;
} LunPz;

enum {
    DJ_DAI,DJ_HAO,DJ_MS,DJ_WZ,DJ_PZ,
    DJ_YJ,DJ_BW,DJ_YD,DJ_FS,DJ_FK,
    DJ_JT,DJ_OK,DJ_SL
};

typedef struct {
    int bh,zt,ms,qs,mb,dh,fh,sl;
} DjJg;

extern const DjPz dj_pz[3];
extern const LunPz lun_pz[4];
extern volatile DjJg dj_jg[3];
extern volatile bool dj_wc,dj_jt;
extern volatile int lun_zb[4];
extern volatile int32_t lun_js[4];
extern volatile bool pid_ting;
extern volatile int pid_gz;

void dj_cs(void);
void dj_tan(void);
void dj_sd(int i,int fx);
void dj_biao(int i);
const DjPz *sd_fw(int i);
bool sd_yx(void);
int du_ms(int bh);
int du_wz(int bh);
int dj_bz(const DjPz *p);
bool fa_wz(int i,int dq,int wz);
bool fa_sl(int bh);
void deng(unsigned ms);

bool dp_cs(void);
void dp_du(void);
void dp_xie(const int zb[4],const int bc[4]);
void dp_kh(const int zb[4]);
void dp_zx(const int zb[4],const int bc[4]);
bool dp_zhix(const int zb[4]);
int dp_zx_jb(int z);
bool dp_hy(const int zb[4]);
int dp_jb(int z,bool hy,int *sx);
void lun_pid(int zb[4],int bc[4],uint32_t dt,CarMode ms);
int pid_bu(float *jf,int wc,uint32_t dt,int xx,int sx,bool fk,bool hy);
void lun_kh(int zb[4],uint32_t dt);
bool lun_jc(const LunPz pz[4]);
bool yk_js(const CarControl *c,int zb[4]);
void yd_ji(const CarControl *c,uint32_t dt);

#endif
