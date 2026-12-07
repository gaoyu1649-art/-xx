#include "xc.h"
#include <stdlib.h>

volatile DjJg dj_jg[3];
volatile bool dj_wc,dj_jt;

static DjPz sd_pz[3];
static int dy[3],dy_ms[3];

static bool xf_nei(const DjPz *p, int z)
{
    if(z>=p->xd && z<=p->sd) return true;
    else return false;
}

static bool bh_jc(int i)
{
    int bh=dj_pz[i].bh;
    if(bh<0 || bh>254) return false;
    for(int j=0;j<3;j++)
    {
        if(j!=i && dj_pz[j].bh==bh)
            return false;
    }
    return true;
}

const DjPz *sd_fw(int i)
{
    if(dj_wc==true && sd_pz[i].ms!=0)
        return &sd_pz[i];
    return &dj_pz[i];
}

int dj_bz(const DjPz *p)
{
    if(p->ms<1 || p->ms>4) return 0;
    if(p->jd!=1 && p->jd!=2) return 0;
    if(p->ms<=2)
        return 2000*p->jd/270;
    else
        return 2000*p->jd/180;
}

static int dj_dong(int i, int dq, int mb, int bz, volatile int *dh, bool *fs)
{
    const DjPz *p=sd_fw(i);
    int qs=dj_jg[i].qs;

    if(dj_jt==true) return DJ_JT;
    if(xf_nei(p,dq)==false || xf_nei(p,mb)==false) return DJ_YJ;
    if(abs(mb-dq)>bz || abs(mb-qs)>bz) return DJ_YJ;

    *fs=true;
    if(fa_wz(i,dq,mb)==false) return DJ_FS;

    int j=0;
    while(j<12)
    {
        deng(30);
        if(dj_jt==true) return DJ_JT;
        if(dj_wc==true && sd_yx()==false) return DJ_JT;

        int z=du_wz(p->bh);
        *dh=z;
        if(z<0) return DJ_WZ;
        if(xf_nei(p,z)==false || abs(z-qs)>bz) return DJ_YJ;
        if(mb>dq && z<dq-1) return DJ_FK;
        if(mb<dq && z>dq+1) return DJ_FK;
        j++;
    }

    if(abs(*dh-mb)>2) return DJ_FK;
    return DJ_OK;
}

void dj_biao(int i)
{
    if(i<0 || i>=3) return;
    if(dj_wc==false || dj_jt==true) return;
    if(bh_jc(i)==false || dj_pz[i].ms!=0) return;

    int bh=dj_pz[i].bh;
    int ms=du_ms(bh);
    int z=du_wz(bh);
    deng(30);

    if(ms<1 || ms>4 || z<500 || z>2500 || du_wz(bh)!=z)
    {
        sd_pz[i].ms=0;
        dy_ms[i]=0;
        return;
    }

    sd_pz[i].ms=0;
    if(dy_ms[i]!=ms)
    {
        dy[i]=z;
        dy_ms[i]=ms;
        return;
    }

    int d=abs(z-dy[i]);
    if(d>=12 && d<=100)
    {
        int xd;
        if(z<dy[i]) xd=z;
        else xd=dy[i];

        sd_pz[i].bh=bh;
        sd_pz[i].ms=ms;
        sd_pz[i].xd=xd;
        sd_pz[i].sd=xd+d;
        sd_pz[i].jd=1;
        dy_ms[i]=0;
    }
}

void dj_cs(void)
{
    int i=0;
    while(i<3)
    {
        volatile DjJg *j=&dj_jg[i];
        const DjPz *p=&dj_pz[i];

        j->bh=p->bh;
        j->zt=DJ_DAI;
        j->ms=-1;
        j->qs=-1;
        j->mb=-1;
        j->dh=-1;
        j->fh=-1;
        j->sl=0;
        if(bh_jc(i)==false)
        {
            j->zt=DJ_HAO;
            i++;
            continue;
        }
        j->ms=du_ms(p->bh);
        deng(15);
        j->qs=du_wz(p->bh);
        deng(15);
        if(j->ms<1 || j->ms>4){
            j->zt=DJ_MS;
            i++;
            continue;
        }
        if(j->qs<0){
            j->zt=DJ_WZ;
            i++;
            continue;
        }

        int bz=dj_bz(p);
        if(p->ms!=j->ms || bz==0 || p->xd<500 || p->sd>2500 || p->xd>=p->sd)
        {
            j->zt=DJ_PZ;
            i++;
            continue;
        }

        int qs=j->qs;
        if(xf_nei(p,qs)==false){
            j->zt=DJ_YJ;
            i++;
            continue;
        }

        int dq=du_wz(p->bh);
        if(dq!=qs){
            j->zt=DJ_BW;
            i++;
            continue;
        }

        int mb=qs+bz;
        if(qs-p->xd > p->sd-qs) mb=qs-bz;
        if(xf_nei(p,mb)==false){
            j->zt=DJ_YJ;
            i++;
            continue;
        }
        if(dj_jt==true){
            j->zt=DJ_JT;
            i++;
            continue;
        }

        j->mb=mb;
        j->zt=DJ_YD;
        bool fs=false;
        int zt=dj_dong(i,dq,mb,bz,&j->dh,&fs);
        if(zt==DJ_OK)
        {
            zt=dj_dong(i,j->dh,qs,bz,&j->fh,&fs);
        }
        if(fs==true) j->sl=fa_sl(p->bh);
        if(j->sl==0 && zt==DJ_OK) zt=DJ_SL;
        j->zt=zt;
        if(zt!=DJ_OK) dj_jt=true;
        deng(30);
        i++;
    }
    dj_wc=true;
}


void dj_sd(int i, int fx)
{
    if(i<0 || i>=3) return;
    if(fx!=1 && fx!=-1) return;
    if(dj_wc==false || dj_jt==true || bh_jc(i)==false) return;

    const DjPz *p=sd_fw(i);
    volatile DjJg *j=&dj_jg[i];

    j->ms=du_ms(p->bh);
    deng(15);
    j->qs=du_wz(p->bh);
    j->mb=-1;
    j->dh=-1;
    j->fh=-1;
    j->sl=0;

    int bz=dj_bz(p);
    if(j->ms<1 || j->ms>4){
        j->zt=DJ_MS;
        return;
    }
    if(j->qs<0){
        j->zt=DJ_WZ;
        return;
    }
    if(bz==0 || j->ms!=p->ms || p->xd<500 || p->sd>2500 || p->xd>=p->sd){
        j->zt=DJ_PZ;
        return;
    }

    int dq=du_wz(p->bh);
    if(dq!=j->qs){
        j->zt=DJ_BW;
        return;
    }

    int mb=dq+fx*bz;
    if(xf_nei(p,dq)==false || xf_nei(p,mb)==false){
        j->zt=DJ_YJ;
        return;
    }
    if(sd_yx()==false){
        j->zt=DJ_JT;
        return;
    }

    j->mb=mb;
    j->zt=DJ_YD;
    bool fs=false;
    int zt=dj_dong(i,dq,mb,bz,&j->dh,&fs);
    if(fs==true)
    {
        j->sl=fa_sl(p->bh);
        if(j->sl==0) zt=DJ_SL;
    }
    if(zt!=DJ_OK && zt!=DJ_JT) dj_jt=true;
    j->zt=zt;
}
