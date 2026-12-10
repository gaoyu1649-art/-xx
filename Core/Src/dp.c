#include "xc.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include <stdlib.h>

enum { DIRECT_PWM_STEP=6, CLOSED_PWM_STEP=9 };

static int sc[4];
static uint16_t sc_js[4];

volatile int lun_zb[4];
volatile int32_t lun_js[4];
volatile bool dp_ok;

bool dp_hy(const int zb[4])
{
    if(zb[0]!=0)
    {
        if(zb[0]==zb[3] && zb[1]==zb[2] && zb[0]==-zb[1])
            return true;
    }
    return false;
}

bool dp_zhix(const int zb[4])
{
    if(zb[0]!=0 && zb[0]==zb[1] && zb[0]==zb[2] && zb[0]==zb[3])
        return true;
    return false;
}

bool dp_cs(void)
{
    if(lun_jc(lun_pz)==false) return false;
    if(!Encoder_StartCounters() || !Motor_StartPwm()) return false;
    Motor_Brake();
    dp_sync_counts();
    return true;
}

void dp_sync_counts(void)
{
    for(int i=0;i<4;i++) {
        sc_js[i]=Encoder_ReadCount(i+1);
        sc[i]=0;
        lun_zb[i]=0;
        lun_js[i]=0;
    }
}

int dp_strafe_jb(int rpm)
{
    int speed=abs(rpm);
    const int min_rpm=STRAFE_MIN_COMMAND*4;
    if(speed<min_rpm) return speed*STRAFE_LOW_BASE_PWM/min_rpm;
    if(speed>STRAFE_WHEEL_MAX_RPM) speed=STRAFE_WHEEL_MAX_RPM;
    int duty=43+speed*31/STRAFE_WHEEL_MAX_RPM;
    return duty<STRAFE_LOW_BASE_PWM ? STRAFE_LOW_BASE_PWM : duty;
}

int dp_jb(int z, bool hy, int *sx)
{
    int dx=abs(z);
    int jb;
    if(dx>40) dx=40;

    if(hy)
    {
        *sx=LUN_ZB_SX;
        jb=dp_strafe_jb(dx*4);
    }
    else
    {
        *sx=60;
        jb=38+dx*16/25;
        if(jb>*sx-6) jb=*sx-6;
    }

    if(z==0) return 0;
    return jb;
}

static void xie(int i,int z,int limit,int step)
{
    // 防反转，先给一拍 0；同向增大占空比也按步长上升。
    if((z>0 && sc[i]<0) || (z<0 && sc[i]>0))
        z=0;

    int ceiling=abs(sc[i])+step;
    if(ceiling>limit) ceiling=limit;
    if(z>ceiling) z=ceiling;
    if(z<-ceiling) z=-ceiling;
    Motor_WritePwm(i+1,z);
    sc[i]=z;
    lun_zb[i]=z;
}

void dp_du(void)
{
    for(int i=0;i<4;i++)
    {
        const LunPz *p=&lun_pz[i];
        int e=p->bm-1;
        uint16_t dq=Encoder_ReadCount(e+1);
        int32_t d=(uint16_t)(dq-sc_js[e]);
        if(d>=32768) d=d-65536;
        sc_js[e]=dq;
        lun_js[i]=d*p->bf;
    }
}

void dp_kh(const int zb[4])
{
    int sx=YK_ZB_SX;
    if(zb[0]==zb[1] && zb[0]==-zb[2] && zb[2]==zb[3])
        sx=XZ_ZB_SX;

    for(int i=0;i<4;i++){
        const LunPz *p=&lun_pz[i];
        xie(p->sc-1,zb[i]*p->df,sx,DIRECT_PWM_STEP);
    }
}

int dp_zx_jb(int z)
{
    int jb=38+abs(z)*32/33;
    if(jb>70) jb=70;
    return jb;
}

void dp_xie(const int zb[4], const int bc[4])
{
    bool hy=dp_hy(zb);
    for(int i=0;i<4;i++)
    {
        const LunPz *p=&lun_pz[i];
        int z=zb[i]*p->df;
        int limit;
        int base;
        if(hy) {
            limit=LUN_ZB_SX;
            base=dp_strafe_jb(yk_target_rpm[i]);
        } else {
            base=dp_jb(z,false,&limit);
        }
        int duty=base+bc[i];
        if(duty<1) duty=1;
        int pwm=z==0 ? 0 : (z>0 ? duty : -duty);
        xie(p->sc-1,pwm,limit,hy ? CLOSED_PWM_STEP : DIRECT_PWM_STEP);
    }
}

void dp_zx(const int zb[4], const int bc[4])
{
    for(int i=0;i<4;i++)
    {
        const LunPz *p=&lun_pz[i];
        int z=zb[i]*p->df;
        int bz=0;
        if(z!=0)
        {
            bz=dp_zx_jb(z)+bc[i];
            if(bz<1) bz=1;
            if(z<0) bz=-bz;
        }
        xie(p->sc-1,bz,ZX_ZB_SX,CLOSED_PWM_STEP);
    }
}
