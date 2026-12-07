#include "comp_PID.h"

//这几个参数别随便改，调了好久
static const float kp=0.22f;
static const float ki=0.45f;
static const float kp_hy_q=0.52f;
static const float ki_hy_q=0.85f;
static const float ki_hy=0.85f;

int pid_bu(float *jf, int wc, uint32_t dt, int xx, int sx, bool fk, bool hy)
{
    float p,bc,jf_x,k;

    if(hy==true && wc>0)
        p=kp_hy_q*wc;
    else
        p=kp*wc;

    bc=p+*jf;

    if(hy==true) jf_x=-30.0f;
    else jf_x=-10.0f;
    if(jf_x<(float)xx) jf_x=(float)xx;

    k=ki;
    if(hy==true)
    {
        if(wc<0) k=ki_hy;
        else k=ki_hy_q;
    }

    if(fk==true)
    {
        if((wc>0 && bc<(float)sx) || (wc<0 && bc>(float)xx))
        {
            *jf = *jf + k*wc*dt/1000.0f;
            if(*jf>25.0f) *jf=25.0f;
        }
    }
    else
    {
        if(hy==true && wc>0 && *jf<0.0f)
        {
            *jf = *jf + k*wc*dt/1000.0f;
            if(*jf>0.0f) *jf=0.0f;
        }
    }

    if(*jf<jf_x) *jf=jf_x;

    bc=p+*jf;
    if(bc>(float)sx) bc=(float)sx;
    if(bc<(float)xx) bc=(float)xx;
    return (int)bc;
}
