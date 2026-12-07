#include "xc.h"
#include "comp_grayscale.h"
#include "comp_chassis.h"
#include <math.h>

#define WHITE_DEBOUNCE 40u
#define SEARCH_MAX_MS 1200u

static float vx,vy,omega,last_omega,search_dir;
static bool in_black,searching,search_done,seen_line;
static unsigned find_cnt;
static uint32_t white_cnt,search_cnt;
static int corner_dir,wait_cnt,search_hint;
extern volatile uint8_t Gray_Raw,gray_white;
volatile uint8_t gray_cal=2;

static void Gray_Calibrate(const CarControl *car)
{
    static bool prev_key;
    static uint8_t last_raw,stable;
    uint8_t raw=Gray_Raw;

    if(raw!=last_raw){
        last_raw=raw;
        stable=1;
    }else{
        if(stable<5) stable++;
    }

    bool key=false;
    if(car->connected==true && car->stick.keys==64) key=true;
    bool press=false;
    if(key==true && prev_key==false) press=true;
    prev_key=key;

    if(press==true)
    {
        if(car->mode==CAR_STOP && stable>=5)
        {
            if(gray_cal==0 || gray_cal==2)
            {
                gray_white=raw;
                gray_cal=1;
            }
            else
            {
                uint8_t black = raw ^ gray_white;
                if((black & 4)!=0 && (black & 0x11)==0)
                    gray_cal=2;
                else
                    gray_cal=3;
            }
        }
    }
}


void GrayState_Detect(const CarControl *car, uint32_t now, int zb[4])
{
    static bool active;

    State_Judge();
    Gray_Calibrate(car);
    Motion_Judge();

    if(car->connected==false || car->mode!=CAR_AUTO || dj_jt==true || dj_wc==false || gray_cal!=2)
    {
        active=false;
        return;
    }

    if(active==false)
    {
        Gray_Init();
        active=true;
        phase=phase0;
        in_black=false;
        searching=false;
        search_done=false;
        seen_line=false;
        find_cnt=0;
        last_omega=0;
        corner_dir=0;
        wait_cnt=0;
        search_hint=0;
    }

    vx=0;
    vy=0;
    omega=0;

    if(Gray!=0 && Gray!=0x1f)
    {
        in_black=false;
        if(find_cnt<3) find_cnt++;
        if(find_cnt>=3)
        {
            seen_line=true;
            searching=false;
            search_done=false;
            omega=Gray_Omega();
            if(Gray==4) omega=0;

            float zhuan=fabsf(omega);
            if(zhuan>1.0f) zhuan=1.0f;
            vx=0.10f-0.035f*zhuan;
        }
    }
    else
    {
        find_cnt=0;
        if(Gray==0x1f)
        {
            if(in_black==false){
                in_black=true;
                search_cnt=now;
            }
            if(seen_line==true && search_done==false && now-search_cnt<350u)
                vx=0.055f;
            else
                search_done=true;
        }
        else
        {
            in_black=false;
            if(seen_line==true && search_done==false)
            {
                if(searching==false)
                {
                    searching=true;
                    white_cnt=now;
                    if(search_hint!=0)
                    {
                        search_dir=(float)search_hint;
                        search_hint=0;
                    }
                    else
                    {
                        if(last_omega<0) search_dir=-1.0f;
                        else search_dir=1.0f;
                    }
                }
                uint32_t dt=now-white_cnt;
                if(dt<WHITE_DEBOUNCE){
                    vx=0.07f;
                    omega=last_omega;
                }
                else if(dt<SEARCH_MAX_MS){
                    omega=search_dir*0.55f;
                }
                else{
                    search_done=true;
                }
            }
        }
    }

    //之前用的，先注释掉
    // if (vx > 0) {
    //     float sx = vx * 3.0f;
    //     if (omega > sx) omega = sx;
    //     if (omega < -sx) omega = -sx;
    // }
    // if (Gray && Gray != 0x1f && find_cnt >= 3) last_omega = omega;
    // float rpm[4];
    // Chassis_decode(-vx, vy, -omega, rpm);
    // for (int i = 0; i < 4; i++) zb[i] = (int)(rpm[i] / 4.0f);

    if(Gray==0x1c || Gray==0x07)
    {
        if(Gray==0x1c) corner_dir=1;
        else corner_dir=-1;
        vx=0.10f;
        omega=0;
        vy=0;
        if(wait_cnt==0) wait_cnt=1;
    }
    else if(wait_cnt!=0)
    {
        if(Gray==0)
        {
            if(corner_dir>0) search_hint=1;
            else search_hint=-1;
            if(searching==true)
            {
                search_dir=(float)search_hint;
                search_hint=0;
            }
            wait_cnt=0;
            corner_dir=0;
        }
        else if(wait_cnt<10)
        {
            wait_cnt++;
        }
        else
        {
            wait_cnt=0;
            corner_dir=0;
        }
    }

    if(vx>0)
    {
        float sx=vx*3.0f;
        if(omega>sx) omega=sx;
        if(omega<-sx) omega=-sx;
    }
    if(Gray!=0 && Gray!=0x1f && find_cnt>=3)
        last_omega=omega;

    float rpm[4];
    Chassis_decode(-vx,vy,-omega,rpm);
    int zuo=(int)(rpm[0]/4.0f);
    int you=(int)(rpm[2]/4.0f);

    if(vx>0)
    {
        if(zuo>-3) zuo=-3;
        if(you>-3) you=-3;
    }
    zb[0]=zuo;
    zb[1]=zuo;
    zb[2]=you;
    zb[3]=you;
}
