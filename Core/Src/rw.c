#include "xc.h"
#include "car_radio.h"
#include "comp_imu.h"
#include "drive_log.h"
#include "cmsis_os.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>

extern volatile float imu_gz_real;
volatile uint32_t boot_reset_flags;

static int sd_i,sd_fx;
static int yaw_lx;
static int yaw_direction;
static float yaw_mb;
static float strafe_yaw_integral;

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

static unsigned active_arm_axes(const RcStick *s)
{
    unsigned axes=0;
    for(int i=0;i<DJ_AXIS_COUNT;i++) {
        if(zhou(s,i)!=0) axes|=1u<<i;
    }
    return axes;
}

static void dj_rw(void *arg)
{
    bool armed=false;
    unsigned blocked_axes=0;
    bool k1=false;
    bool startup=true;
    int previous_axis=-1,previous_direction=0;
    CarMode previous_mode=CAR_STOP;
    (void)arg;
    osDelay(350);
    dj_cs();

    while(1)
    {
        CarControl c = Radio_Read();
        if(startup || c.mode!=previous_mode) {
            CarMode mode=c.mode;
            bool fold=mode==CAR_AUTO || (startup && mode==CAR_STOP);
            previous_mode=mode;
            startup=false;
            if(fold) dj_gantry(mode,gantry_down_position);
            c=Radio_Read();
        }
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

        if(Radio_TakeArmHome()) {
            armed=false;
            previous_axis=-1;
            dj_home();
            /* 只等待仍被拨住的轴回中，中心位的轴可以直接接收下一次手势。 */
            c=Radio_Read();
            armed=c.mode==CAR_ARM && c.connected && !dj_jt;
            blocked_axes=active_arm_axes(&c.stick);
            osDelay(15);
            continue;
        }

        if(c.mode!=CAR_ARM || !c.connected || dj_jt)
        {
            armed=false;
            blocked_axes=0;
            previous_axis=-1;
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
                } else {
                    blocked_axes&=~(1u<<i);
                }
                i++;
            }
            if(gs==0) {
                armed=true;
                previous_axis=-1;
            } else if(gs==1 && armed) {
                if(c.stick.keys==0 && !(blocked_axes & (1u<<sd_i))) {
                    bool first=previous_axis!=sd_i || previous_direction!=sd_fx;
                    dj_sd(sd_i,sd_fx,first);
                    int status=dj_jg[sd_i].zt;
                    if(status==DJ_OK) {
                        previous_axis=sd_i;
                        previous_direction=sd_fx;
                    } else {
                        previous_axis=-1;
                        if(status!=DJ_JT) blocked_axes|=1u<<sd_i;
                    }
                }
            }
        }
        osDelay(15);
    }
}

bool arm_position_allowed(CarMode mode)
{
    CarControl c=Radio_Read();
    if(dj_jt || c.mode!=mode) return false;
    return mode==CAR_STOP || (c.connected && (mode==CAR_ARM || mode==CAR_AUTO));
}

static bool arm_input_allowed(bool allow_neutral)
{
    CarControl c = Radio_Read();
    if(c.connected==false) return false;
    if(c.mode!=CAR_ARM) return false;
    if(dj_jt==true) return false;
    if(c.stick.keys!=0 || c.arm_home_requested) return false;
    int direction=zhou(&c.stick,sd_i);
    if(direction!=sd_fx && !(allow_neutral && direction==0)) return false;
    for(int i=0;i<DJ_AXIS_COUNT;i++)
        if(i!=sd_i && zhou(&c.stick,i)!=0) return false;
    return true;
}

bool sd_yx(void)
{
    return arm_input_allowed(false);
}

bool sd_clamp_step_allowed(void)
{
    return sd_i==DJ_CLAMP && arm_input_allowed(true);
}


static int yaw_bu(const int zb[4], int bc[4])
{
    if(imu_ready==0u || pid_ting==true)
    {
        yaw_lx=0;
        return 0;
    }
    if(zb[0]==0 || zb[1]==0 || zb[2]==0 || zb[3]==0)
    {
        yaw_lx=0;
        return 0;
    }
    int direction=zb[0]>0 ? 1 : -1;
    if(yaw_lx!=1 || yaw_direction!=direction)
    {
        yaw_mb=yaw_angle;
        yaw_lx=1;
        yaw_direction=direction;
        return 0;
    }

    float wc=remainderf(yaw_mb-yaw_angle,360.0f);
    if(fabsf(wc)<YAW_SQ) wc=0.0f;

    float u=(float)YAW_FX*(YAW_KP*wc-YAW_KD*imu_gz_real);
    float limit=(float)YAW_SX;
    if(u>limit) u=limit;
    if(u<-limit) u=-limit;

    int dw=(int)lroundf(u);
    if(dw==0) return 0;

    for(int i=0;i<4;i++)
    {
        int d;
        if(i<2) d=-dw;
        else d=dw;

        if(zb[i]>0) bc[i]=bc[i]+d;
        else bc[i]=bc[i]-d;
    }
    return dw;
}

static int strafe_yaw_rpm(int first_command, uint32_t dt)
{
    if(!imu_ready || pid_ting) {
        yaw_lx=0;
        return 0;
    }
    int direction=first_command>0 ? 1 : -1;
    if(yaw_lx!=2 || yaw_direction!=direction) {
        yaw_lx=2;
        yaw_direction=direction;
        yaw_mb=yaw_angle;
        strafe_yaw_integral=0.0f;
    }

    float error=remainderf(yaw_mb-yaw_angle,360.0f);
    if(fabsf(error)<YAW_SQ) error=0.0f;
    // 横移的航向环输出差速 RPM，轮速环统一将目标换成 PWM。
    float pd=STRAFE_YAW_KP*error-STRAFE_YAW_KD*imu_gz_real;
    float request=pd+strafe_yaw_integral;
    const float limit=(float)STRAFE_YAW_MAX_RPM;
    if(dt<=80u && (fabsf(request)<limit || request*error<0.0f)) {
        strafe_yaw_integral+=STRAFE_YAW_KI*error*(float)dt*0.001f;
        if(strafe_yaw_integral>STRAFE_YAW_I_MAX_RPM) strafe_yaw_integral=STRAFE_YAW_I_MAX_RPM;
        if(strafe_yaw_integral< -STRAFE_YAW_I_MAX_RPM) strafe_yaw_integral=-STRAFE_YAW_I_MAX_RPM;
    }
    request=pd+strafe_yaw_integral;
    if(request>limit) request=limit;
    if(request< -limit) request=-limit;
    return YAW_FX*(int)lroundf(request);
}


static void yk_rw(void *arg)
{
    uint32_t sc;
    CarMode previous_mode=CAR_STOP;
    (void)arg;

    boot_reset_flags=RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    DBGMCU->CR &= ~DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR = 0xcccc;
    IWDG->KR = 0x5555;
    IWDG->PR = 4; //400ms左右
    IWDG->RLR = 249;
    while((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU))!=0u);
    IWDG->KR = 0xaaaa;

    sc = HAL_GetTick();

    for(;;)
    {
        uint32_t sj;
        sj=HAL_GetTick();
        if(sj-sc>=10u)
        {
            if(dp_ok==true)
            {
                int zb[4];
                int bc[4];
                DrivePath log_path=DRIVE_IDLE;
                int yaw_pwm=0;
                CarControl c=Radio_Read();
                bool hh=yk_js(&c,zb);
                if(c.mode!=CAR_AUTO) {
                    if(previous_mode==CAR_AUTO) dp_sync_counts();
                    else dp_du();
                }
                previous_mode=c.mode;

                if(gantry_busy)
                {
                    int stopped[4]={0};
                    yaw_lx=0;
                    lun_kh(stopped,sj-sc);
                    dp_kh(stopped);
                    log_path=DRIVE_INTERLOCK;
                }
                else if(c.mode==CAR_AUTO)
                {
                    /* 循迹模式：底盘交给 GrayState_Detect + PID_control，本任务绝不写电机 */
                    yaw_lx=0;
                }
                else if(c.mode==CAR_DRIVE)
                {
                    if(hh==false && dp_hy(zb)==true)
                    {
                        int dx=(abs(c.stick.y)-110)*40/890;
                        if(dx<STRAFE_MIN_COMMAND) dx=STRAFE_MIN_COMMAND;
                        for(int i=0;i<4;i++){
                            if(zb[i]>0) zb[i]=dx;
                            else zb[i]=-dx;
                        }
                        int yaw_rpm=strafe_yaw_rpm(zb[0],sj-sc);
                        lun_pid(zb,bc,sj-sc,c.mode,yaw_rpm);
                        if(pid_ting) yaw_lx=0;
                        dp_xie(zb,bc);
                        log_path=DRIVE_STRAFE;
                    }
                    else
                    {
                        if(hh==false && dp_zhix(zb)==true)
                        {
                            int dx=(abs(c.stick.x)-110)*33/890;
                            if(dx<1) dx=1;
                            for(int i=0;i<4;i++){
                                if(zb[i]>0) zb[i]=dx;
                                else zb[i]=-dx;
                            }
                            lun_pid(zb,bc,sj-sc,c.mode,0);
                            yaw_pwm=yaw_bu(zb,bc);
                            dp_zx(zb,bc);
                            log_path=DRIVE_STRAIGHT;
                        }
                        else
                        {
                            yaw_lx=0;
                            lun_kh(zb,sj-sc);
                            dp_kh(zb);
                            log_path=DRIVE_DIRECT;
                        }
                    }
                }
                else
                {
                    yaw_lx=0;
                    lun_pid(zb,bc,sj-sc,c.mode,0);
                    dp_xie(zb,bc);
                }
                DriveLog_Record(&c,sj,log_path,zb,bc,yaw_pwm,yaw_lx!=0,yaw_mb);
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
