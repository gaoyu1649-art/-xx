#include "xc.h"
#include "car_radio.h"
#include "comp_imu.h"
#include "cmsis_os.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>

extern volatile float imu_gz_real;

volatile bool dp_ok;
static int sd_i,sd_fx;
static int yaw_lx;
static float yaw_mb;

static int fang(int z)
{
    if(z>220)
        return 1;
    else if(z<-220)
        return -1;
    else
        return 0;
}

static int zhou(const RcStick *s, int i)
{
    if(i==0){
        return -fang(s->w);
    }
    if(i==1){
        return -fang(s->x);
    }
    return fang(s->s);
}


static void dj_rw(void *arg)
{
    bool zb=false;
    bool k1=false;
    (void)arg;
    osDelay(350);
    dj_cs();

    while(1)
    {
        CarControl c = Radio_Read();
        bool an=false;
        if(c.connected==true && c.stick.keys==32)
            an=true;

        if(an==true && k1==false)
        {
            if(c.mode==CAR_STOP)
            {
                dj_tan();
            }
        }
        k1=an;

        if(c.mode!=CAR_ARM || c.connected==false || dj_jt==true)
        {
            zb=false;
        }
        else
        {
            int gs=0;
            int i=0;
            while(i<3)
            {
                int fx=zhou(&c.stick,i);
                if(fx!=0){
                    gs++;
                    sd_i=i;
                    sd_fx=fx;
                }
                i++;
            }
            if(gs==1)
            {
                if(zb==true)
                {
                    if(c.stick.keys==4)
                        dj_biao(sd_i);
                    if(c.stick.keys==0)
                        dj_sd(sd_i,sd_fx);
                }
            }
            if(gs==0) zb=true;
            else zb=false;
        }
        osDelay(15);
    }
}

bool sd_yx(void)
{
    CarControl c = Radio_Read();
    if(c.connected==false) return false;
    if(c.mode!=CAR_ARM) return false;
    if(dj_jt==true) return false;
    if(c.stick.keys!=0) return false;
    if(zhou(&c.stick,sd_i)==sd_fx)
        return true;
    else
        return false;
}


static void yaw_bu(const int zb[4], int bc[4], int lx)
{
    if(imu_ready==0u || pid_ting==true || lx==0)
    {
        yaw_lx=0;
        return;
    }
    if(zb[0]==0 || zb[1]==0 || zb[2]==0 || zb[3]==0)
    {
        yaw_lx=0;
        return;
    }
    if(yaw_lx!=lx)
    {
        yaw_mb=yaw_angle;
        yaw_lx=lx;
        return;
    }

    float wc=yaw_mb-yaw_angle;
    if(fabsf(wc)<YAW_SQ) wc=0.0f;

    float u=(float)YAW_FX*(YAW_KP*wc-YAW_KD*imu_gz_real);
    if(u>(float)YAW_SX) u=(float)YAW_SX;
    if(u<-(float)YAW_SX) u=-(float)YAW_SX;

    int dw=(int)u;
    if(dw==0) return;

    for(int i=0;i<4;i++)
    {
        int d;
        if(i<2) d=-dw;
        else d=dw;

        if(zb[i]>0) bc[i]=bc[i]+d;
        else bc[i]=bc[i]-d;
    }
}


static void yk_rw(void *arg)
{
    uint32_t sc;
    (void)arg;

    //看门狗复位的话先锁死，不然老是重启测舵机
    if((RCC->CSR & RCC_CSR_IWDGRSTF)!=0u){
        dj_jt=true;
    }
    DBGMCU->CR &= ~DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR = 0xcccc;
    IWDG->KR = 0x5555;
    IWDG->PR = 4; //400ms左右
    IWDG->RLR = 249;
    while((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU))!=0u);
    IWDG->KR = 0xaaaa;

    Radio_Start();
    dp_ok = dp_cs();
    sc = HAL_GetTick();

    for(;;)
    {
        uint32_t sj;
        Radio_Poll();
        sj=HAL_GetTick();
        if(sj-sc>=10u)
        {
            if(dp_ok==true)
            {
                int zb[4];
                int bc[4];
                CarControl c=Radio_Read();
                bool hh=yk_js(&c,zb);
                dp_du();

                if(c.mode==CAR_AUTO)
                {
                    /* 循迹模式：底盘交给 GrayState_Detect + PID_control，本任务绝不写电机 */
                    yaw_lx=0;
                }
                else if(c.mode==CAR_DRIVE)
                {
                    if(hh==false && dp_hy(zb)==true)
                    {
                        int dx=(abs(c.stick.x)-110)*40/890;
                        if(dx<1) dx=1;
                        for(int i=0;i<4;i++){
                            if(zb[i]>0) zb[i]=dx;
                            else zb[i]=-dx;
                        }
                        lun_pid(zb,bc,sj-sc,c.mode);
                        yaw_bu(zb,bc,2);
                        dp_xie(zb,bc);
                    }
                    else
                    {
                        if(hh==false && dp_zhix(zb)==true)
                        {
                            int dx=(abs(c.stick.y)-110)*30/890;
                            if(dx<1) dx=1;
                            for(int i=0;i<4;i++){
                                if(zb[i]>0) zb[i]=dx;
                                else zb[i]=-dx;
                            }
                            lun_pid(zb,bc,sj-sc,c.mode);
                            yaw_bu(zb,bc,1);
                            dp_zx(zb,bc);
                        }
                        else
                        {
                            yaw_lx=0;
                            lun_kh(zb,sj-sc);
                            dp_kh(zb);
                        }
                    }
                }
                else
                {
                    yaw_lx=0;
                    lun_pid(zb,bc,sj-sc,c.mode);
                    dp_xie(zb,bc);
                }
                yd_ji(&c,sj-sc);
            }
            DBGMCU->CR &= ~DBGMCU_CR_DBG_IWDG_STOP;
            IWDG->KR = 0xaaaa;
            sc=sj;
        }
        osDelay(2);
    }
}

void RcTasks_Start(void)
{
    osThreadAttr_t dj = {0};
    osThreadAttr_t yk = {0};
    dj.name="dj";
    dj.stack_size=1024;
    dj.priority=osPriorityNormal;

    yk.name="yk";
    yk.stack_size=1024;
    yk.priority=osPriorityAboveNormal;

    if(osThreadNew(yk_rw,NULL,&yk)==NULL)
        Error_Handler();
    if(osThreadNew(dj_rw,NULL,&dj)==NULL)
        Error_Handler();
}
