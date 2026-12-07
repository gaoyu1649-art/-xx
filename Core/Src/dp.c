#include "xc.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include <stdlib.h>

static int sc[4];
static uint16_t sc_js[4];
#define HY_QB 50

volatile int lun_zb[4];
volatile int32_t lun_js[4];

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
    if(!Motor_StartPwm() || !Encoder_StartCounters()) return false;

    int i=0;
    while(i<4)
    {
        sc_js[i]=Encoder_ReadCount(i+1);
        i++;
    }
    return true;
}

int dp_jb(int z, bool hy, int *sx)
{
    int dx=abs(z);
    int jb;
    if(dx>40) dx=40;

    if(hy==true)
    {
        *sx=LUN_ZB_SX;
        jb=HY_QB+dx*(80-HY_QB)/40;
    }
    else
    {
        *sx=60;
        jb=38+dx*16/25;
    }

    if(jb > *sx-6) jb = *sx-6;
    if(z==0) return 0;
    return jb;
}

static void xie(int i, int z, int bc, bool hy, int kh_sx, int qb)
{
    //防反转，先给一拍0
    if((z>0 && sc[i]<0) || (z<0 && sc[i]>0))
        z=0;

    int bu=6;
    if(hy==true || qb>0) bu=12;
    int shang=abs(sc[i])+bu;
    if(qb>0 && sc[i]==0 && z!=0)
    {
        shang=qb;
        if(kh_sx>=0 && shang>kh_sx) shang=kh_sx;
        if(hy==true && shang>LUN_ZB_SX) shang=LUN_ZB_SX;
        if(shang>100) shang=100;
        if(kh_sx>=0)
        {
            if(z>0) z=shang;
            else z=-shang;
        }
    }

    if(kh_sx>=0)
    {
        if(qb<=0 || sc[i]!=0)
        {
            int sx=kh_sx;
            if(sx>100) sx=100;
            if(z>sx) z=sx;
            if(z<-sx) z=-sx;
        }
    }
    else
    {
        if(z!=0)
        {
            int dm,sx;
            int bz=dp_jb(z,hy,&dm)+bc;
            if(bz<1) bz=1;
            if(bz>dm) bz=dm;

            if(sc[i]!=0)
            {
                if(hy==true) sx=abs(sc[i])+12;
                else sx=abs(sc[i])+6;
            }
            else
            {
                if(hy==true)
                {
                    if(qb>0) sx=shang;
                    else sx=HY_QB;
                }
                else sx=38;
            }
            if(bz>sx) bz=sx;
            if(z>0) z=bz;
            else z=-bz;
        }
    }

    // 8V 动力轨先缓起，停车可以直接归零。
    if(z>shang) z=shang;
    if(z<-shang) z=-shang;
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
        xie(p->sc-1,zb[i]*p->df,0,false,sx,0);
    }
}

int dp_zx_jb(int z)
{
    int jb=45+abs(z)*25/30;
    if(jb>ZX_ZB_SX-5) jb=ZX_ZB_SX-5;
    return jb;
}

void dp_xie(const int zb[4], const int bc[4])
{
    bool hy=dp_hy(zb);
    int qb=0;
    if(hy==true)
    {
        if(zb[0]<0) qb=YPY_QB;
        else qb=ZPY_QB;
    }
    for(int i=0;i<4;i++)
    {
        const LunPz *p=&lun_pz[i];
        xie(p->sc-1,zb[i]*p->df,bc[i],hy,-1,qb);
    }
}

void dp_zx(const int zb[4], const int bc[4])
{
    int qb;
    if(zb[0]<0) qb=YPY_QB;
    else qb=ZPY_QB;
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
        xie(p->sc-1,bz,0,false,ZX_ZB_SX,qb);
    }
}
