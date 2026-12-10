#include "xc.h"
#include <string.h>

void Control_CheckLink(CarControl *c, uint32_t sj)
{
    if(c->connected==true)
    {
        if(sj - c->received < RC_DIAOXIAN_MS)
        {
            return;
        }
    }
    c->connected = false;
    c->mode = CAR_STOP;
    memset(&c->stick, 0, sizeof(c->stick));
}

static int yg(int z, int sq)
{
    if(z > sq)
    {
        return (z - sq) * 1000 / (1000 - sq);
    }
    else if(z < -sq)
    {
        return (z + sq) * 1000 / (1000 - sq);
    }
    else
    {
        return 0;
    }
}


void Control_Accept(CarControl *c, const RcStick *s, uint32_t sj)
{
    bool k3=false,k4=false,k8=false;

    Control_CheckLink(c,sj);
    if(c->connected==true)
    {
        if(s->keys==1 &&(c->previous_keys & 1)==0) k3=true;
        if(s->keys==2 &&(c->previous_keys & 2)==0) k4=true;
        if(s->keys==16 && (c->previous_keys & 16)==0) k8=true;
    }

    c->connected=true;
    c->received=sj;
    c->previous_keys=s->keys;
    c->stick=*s;

    if((s->keys & 8)!=0)
    {
        if(dj_wc==false) dj_jt=true;
        c->mode=CAR_STOP;
    }
    else
    {
        if(dj_wc==false || dj_jt==true)
        {
            c->mode=CAR_STOP;
        }
        else
        {
            if(k8==true)
            {
                if(c->mode==CAR_AUTO) c->mode=CAR_STOP;
                else
                {
                    if(yg(s->x,110)==0 && yg(s->y,110)==0 && yg(s->w,220)==0)
                        c->mode=CAR_AUTO;
                }
            }
            else if(k4==true)
            {
                if(c->mode==CAR_ARM) c->mode=CAR_STOP;
                else
                {
                    if(yg(s->x,110)==0 && yg(s->y,110)==0 && yg(s->w,220)==0 && yg(s->s,110)==0)
                        c->mode=CAR_ARM;
                }
            }
            else if(k3==true)
            {
                if(c->mode==CAR_DRIVE) c->mode=CAR_STOP;
                else
                {
                    if(yg(s->x,110)==0 && yg(s->y,110)==0 && yg(s->w,220)==0)
                        c->mode=CAR_DRIVE;
                }
            }
        }
    }
}

bool yk_js(const CarControl *c, int zb[4])
{
    int x,y,w;
    int z[4];
    int d=0;
    int sx;

    for(int i=0;i<4;i++)
    {
        zb[i]=0;
    }

    if(dj_wc==false || dj_jt==true || c->connected==false || c->mode!=CAR_DRIVE)
        return false;

    x=yg(c->stick.y,110);
    y=-yg(c->stick.x,110);
    w=yg(c->stick.w,220);
    bool hh=(x!=0)+(y!=0)+(w!=0)>1;

    z[0]=x-y-w;
    z[1]=x+y-w;
    z[2]=x+y+w;
    z[3]=x-y+w;

    for(int i=0;i<4;i++)
    {
        if(z[i]>d) d=z[i];
        if(-z[i]>d) d=-z[i];
    }

    // 横移和旋转用各自的上限。
    sx=YK_ZB_SX;
    if(x==0 && w==0 && y!=0) sx=LUN_ZB_SX;
    if(x==0 && y==0 && w!=0) sx=XZ_ZB_SX;

    if(d!=0)
    {
        if(hh==true && d<1000) d=1000;
        int i=0;
        while(i<4)
        {
            zb[i]=z[i]*sx/d;
            i++;
        }
    }
    return hh;
}

bool lun_jc(const LunPz pz[4])
{
    for(int i=0;i<4;i++)
    {
        const LunPz *p=&pz[i];
        if(p->sc<1 || p->sc>4 || p->bm<1 || p->bm>4)
            return false;
        if(p->df!=1 && p->df!=-1)
            return false;
        if(p->bf!=1 && p->bf!=-1)
            return false;
        for(int j=0;j<i;j++)
        {
            if(p->sc==pz[j].sc || p->bm==pz[j].bm)
                return false;
        }
    }
    return true;
}
