#include "xc.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    int n,sj,yg;
    int zb[4];
    int js[4];
} YdJl;

volatile YdJl hy_jl[2],yd_jl[4];
volatile int hy_gz[2],hy_qb[2][4];
volatile int yd_gz[4],yd_qb[4][4],yd_mb[6][4];
extern volatile int yk_target_rpm[4];

void yd_ji(const CarControl *c, uint32_t dt)
{
    static YdJl jl;
    static int sc=-1;
    static int qb[4],qd[4],mb[4];
    static bool wc;

    int fx=-1,yg=0;

    if(c->mode==CAR_DRIVE && c->connected==true)
    {
        int x=c->stick.y;
        int y=-c->stick.x;
        int w=c->stick.w;

        if(abs(x)<=110 && abs(w)<=220 && abs(y)>=250){
            if(y>0) fx=1;
            else fx=0;
            yg=y;
        }
        if(abs(y)<=110 && abs(w)<=220 && abs(x)>=250){
            if(x>0) fx=3;
            else fx=2;
            yg=x;
        }
        if(abs(x)<=110 && abs(y)<=110 && abs(w)>=350){
            if(w>0) fx=5;
            else fx=4;
            yg=w;
        }
    }

    if(sc>=0 && wc==false)
    {
        if(fx!=sc || pid_ting==true)
        {
            volatile YdJl *r;
            if(sc<2) r=&hy_jl[sc];
            else r=&yd_jl[sc-2];

            if(jl.n>0 && (pid_ting==true || jl.sj>=300 || r->sj<300))
            {
                volatile int *q;
                if(sc<2) q=hy_qb[sc];
                else q=yd_qb[sc-2];

                for(int i=0;i<4;i++)
                {
                    q[i]=qb[i];
                    yd_mb[sc][i]=mb[i]/jl.n;
                }

                if(sc<2)
                {
                    if(pid_ting==true) hy_gz[sc]=pid_gz;
                    else hy_gz[sc]=0;
                }
                else
                {
                    if(pid_ting==true) yd_gz[sc-2]=pid_gz;
                    else yd_gz[sc-2]=0;
                }
                *r=jl;
            }
            wc=true;
        }
    }

    if(fx!=sc)
    {
        memset(&jl,0,sizeof(jl));
        for(int i=0;i<4;i++)
        {
            qb[i]=-1;
            qd[i]=-1;
            mb[i]=0;
        }
        sc=fx;
        wc=false;
    }

    if(fx<0 || wc==true || jl.n>=1000 || dt>80u) return;

    int sj=jl.sj;
    jl.n++;
    jl.sj=jl.sj+(int)dt;
    if(abs(yg)>abs(jl.yg)) jl.yg=yg;

    int i=0;
    while(i<4)
    {
        int z=lun_zb[lun_pz[i].sc-1]*lun_pz[i].df;
        if(abs(z)>abs(jl.zb[i])) jl.zb[i]=z;
        jl.js[i]=jl.js[i]+lun_js[i];
        mb[i]=mb[i]+yk_target_rpm[i];

        if(qb[i]<0)
        {
            int d=0;
            if(z>0) d=lun_js[i];
            else if(z<0) d=-lun_js[i];

            if(d<2) qd[i]=-1;
            else
            {
                if(qd[i]<0) qd[i]=sj;
                else qb[i]=qd[i];
            }
        }
        i++;
    }
}
