#include "xc.h"
#include "cmsis_os.h"
#include <stdlib.h>

volatile DjJg dj_jg[DJ_AXIS_COUNT];
volatile bool dj_wc,dj_jt;
volatile bool gantry_busy;
volatile int lift_bus_voltage=-1;

static DjPz sd_pz[DJ_AXIS_COUNT];
static int clamp_initial_position=-1;

static bool xf_nei(const DjPz *p, int z)
{
    return z>=p->xd && z<=p->sd;
}

static bool bh_jc(int i)
{
    int bh=dj_pz[i].bh;
    if(bh<0 || bh>254) return false;
    for(int j=0;j<DJ_AXIS_COUNT;j++)
        if(j!=i && dj_pz[j].bh==bh) return false;
    return true;
}

static bool angle_mode(int mode)
{
    return mode>=1 && mode<=4;
}

static bool timed_mode(int mode)
{
    return mode==7 || mode==8;
}

const DjPz *sd_fw(int i)
{
    if(dj_wc && sd_pz[i].ms!=0) return &sd_pz[i];
    return &dj_pz[i];
}

int dj_bz(const DjPz *p)
{
    if(!angle_mode(p->ms) || p->jd<1 || p->jd>10) return 0;
    return 2000*p->jd/(p->ms<=2 ? 270 : 180);
}

void dj_cs(void)
{
    dj_wc=false;
    clamp_initial_position=-1;
    for(int i=0;i<DJ_AXIS_COUNT;i++)
    {
        const DjPz *p=&dj_pz[i];
        volatile DjJg *j=&dj_jg[i];
        sd_pz[i]=*p;
        *j=(DjJg){ .bh=p->bh, .zt=DJ_HAO, .ms=-1, .qs=-1, .mb=-1, .dh=-1, .fh=-1 };
        if(!bh_jc(i)) continue;

        j->ms=du_ms(p->bh);
        j->zt=DJ_MS;
        if(i==DJ_LIFT)
        {
            if(timed_mode(j->ms)) j->zt=DJ_OK;
            continue;
        }
        if(!angle_mode(j->ms)) continue;
        sd_pz[i].ms=j->ms;

        j->qs=du_wz(p->bh);
        if(j->qs<0)
        {
            j->zt=DJ_WZ;
            continue;
        }
        j->zt=xf_nei(p,j->qs) ? DJ_OK : DJ_YJ;
        if(i==DJ_CLAMP && j->zt==DJ_OK) clamp_initial_position=j->qs;
    }
    dj_wc=true;
}

static bool wait_while_allowed(unsigned duration,bool (*allowed)(void))
{
    for(unsigned elapsed=0;elapsed<duration;elapsed+=20u)
    {
        if(!allowed()) return false;
        deng(20u);
    }
    return allowed();
}

static int stop_motion(int id, int status)
{
    if(fa_stop(id) || fa_stop(id)) return status;
    return DJ_STOP_FAIL;
}

static int position_axis(int axis,CarMode mode,int target)
{
    const DjPz *p=&dj_pz[axis];
    volatile DjJg *j=&dj_jg[axis];
    j->mb=target;
    j->dh=-1;
    if(!bh_jc(axis)) return DJ_HAO;
    if(!xf_nei(p,target)) return DJ_PZ;

    int start=-1;
    for(unsigned attempt=0;attempt<3;attempt++) {
        if(!arm_position_allowed(mode)) return DJ_JT;
        j->ms=du_ms(p->bh);
        bool valid=axis==DJ_GANTRY ? j->ms==3 || j->ms==4 : angle_mode(j->ms);
        if(j->ms>0 && !valid) return DJ_MS;
        if(j->ms>0 && (start=du_wz(p->bh))>=0) break;
        if(attempt<2) deng(80u);
    }
    if(j->ms<=0) return DJ_MS;
    if(start<0) return DJ_WZ;
    sd_pz[axis].ms=j->ms;
    j->qs=start;
    if(start<p->xd-12 || start>p->sd+12) return DJ_YJ;
    if(abs(start-target)<=12) {
        j->dh=start;
        return DJ_OK;
    }

    int duration=250+abs(target-start)*(int)gantry_ms_per_100_p/100;
    j->zt=DJ_YD;
    if(axis==DJ_CLAMP) {
        if(!fa_clamp_enable(false)) return DJ_FS;
        deng(20u);
        if(!arm_position_allowed(mode)) return DJ_JT;
    }
    if(!fa_axis_position(axis,mode,target,duration)) return stop_motion(p->bh,DJ_FS);
    for(int elapsed=0;elapsed<duration+200;elapsed+=20) {
        if(!arm_position_allowed(mode)) return stop_motion(p->bh,DJ_JT);
        deng(20u);
    }
    if(!arm_position_allowed(mode)) return stop_motion(p->bh,DJ_JT);
    j->dh=du_wz(p->bh);
    if(j->dh<0) return DJ_WZ;
    return abs(j->dh-target)<=20 ? DJ_OK : DJ_FK;
}

void dj_gantry(CarMode mode,int target)
{
    if(!dj_wc || !arm_position_allowed(mode)) return;
    gantry_busy=true;
    dj_jg[DJ_GANTRY].zt=position_axis(DJ_GANTRY,mode,target);
    gantry_busy=false;
}

static bool home_allowed(void)
{
    return arm_position_allowed(CAR_ARM);
}

void dj_home(void)
{
    if(!dj_wc || !home_allowed()) return;
    gantry_busy=true;

    /* 360° 定时轴没有绝对行程反馈。停止输出，保留当前高度。 */
    (void)fa_lift_neutral();
    int stopped=stop_motion(dj_pz[DJ_LIFT].bh,DJ_OK);
    dj_jg[DJ_LIFT].zt=stopped;
    /* 如果未获停止回包，等最后一个定时驱动帧到期再移动角度轴。 */
    if((stopped!=DJ_STOP_FAIL || wait_while_allowed(lift_frame_ms,home_allowed)) && home_allowed()) {
        int home=clamp_initial_position>=0 ? clamp_initial_position : clamp_home_position;
        dj_jg[DJ_CLAMP].zt=position_axis(DJ_CLAMP,CAR_ARM,home);
        if(home_allowed())
            dj_jg[DJ_GANTRY].zt=position_axis(DJ_GANTRY,CAR_ARM,gantry_down_position);
    }
    gantry_busy=false;
}

static int move_lift(volatile DjJg *j, int direction)
{
    if(!timed_mode(j->ms)) return DJ_MS;
    if(!sd_yx()) return DJ_JT;
    j->zt=DJ_YD;
    int status=DJ_OK;
    unsigned low_samples=0;
    uint32_t sampled_at=osKernelGetTickCount();
    while(sd_yx() && status==DJ_OK) {
        if(!fa_lift(direction)) {
            status=DJ_FS;
            break;
        }
        uint32_t sent_at=osKernelGetTickCount();
        while(sd_yx() && osKernelGetTickCount()-sent_at<lift_refresh_ms) {
            uint32_t now=osKernelGetTickCount();
            if(now-sampled_at>=160u) {
                sampled_at=now;
                int voltage=du_voltage(j->bh);
                if(voltage>=0) lift_bus_voltage=voltage;
                low_samples=(voltage>=0 && (unsigned)voltage<lift_voltage_min) ? low_samples+1u : 0u;
                if(low_samples>=2u) {
                    status=DJ_LOW_VOLTAGE;
                    break;
                }
            }
            deng(10u);
        }
    }

    (void)fa_lift_neutral();
    int stopped=stop_motion(j->bh,status);
    return status==DJ_LOW_VOLTAGE ? status : stopped;
}

static int move_angle(int i,const DjPz *p,volatile DjJg *j,int direction,bool new_gesture)
{
    if(!angle_mode(j->ms)) return DJ_MS;
    int step=dj_bz(p);
    if(j->ms!=p->ms || step==0 || p->xd>=p->sd) return DJ_PZ;

    int current=du_wz(p->bh);
    j->qs=current;
    if(current<0) return DJ_WZ;
    if(!xf_nei(p,current)) return DJ_YJ;

    int end=direction>0 ? p->sd : p->xd;
    if(abs(end-current)<=4) return DJ_OK;
    if(!sd_yx()) return DJ_JT;

    if(i==DJ_CLAMP && new_gesture) {
        if(!fa_clamp_enable(true)) return DJ_FS;
        deng(20u);
        if(!sd_yx()) return DJ_JT;
    }
    unsigned duration=arm_step_ms[i];
    bool (*allowed)(void)=i==DJ_CLAMP ? sd_clamp_step_allowed : sd_yx;
    int progress_pos=current;
    uint32_t progress_at=osKernelGetTickCount();
    for(;;) {
        int target=current+direction*step;
        if(target>p->sd) target=p->sd;
        if(target<p->xd) target=p->xd;
        j->qs=current;
        j->mb=target;
        j->zt=DJ_YD;
        if(!fa_wz(i,current,target)) return stop_motion(p->bh,DJ_FS);

        unsigned wait=target==end || duration<arm_refresh_ms ? duration : arm_refresh_ms;
        if(!wait_while_allowed(wait,allowed)) return stop_motion(p->bh,DJ_JT);
        current=du_wz(p->bh);
        bool held=sd_yx();
        if(!held && wait<duration) {
            if(!wait_while_allowed(duration-wait,allowed)) return stop_motion(p->bh,DJ_JT);
            current=du_wz(p->bh);
        }
        j->dh=current;
        if(current<0) return stop_motion(p->bh,DJ_WZ);
        if(!xf_nei(p,current)) return stop_motion(p->bh,DJ_YJ);
        if(!allowed()) return stop_motion(p->bh,DJ_JT);
        if(!held || abs(end-current)<=4) return abs(current-target)<=12 ? DJ_OK : DJ_FK;

        uint32_t now=osKernelGetTickCount();
        if((current-progress_pos)*direction>=5) {
            progress_pos=current;
            progress_at=now;
        } else if(now-progress_at>=500u) {
            (void)stop_motion(p->bh,DJ_FK);
            return DJ_FK;
        }
        if(!sd_yx()) return stop_motion(p->bh,DJ_JT);
    }
}

void dj_sd(int i,int fx,bool new_gesture)
{
    if(i<0 || i>=DJ_AXIS_COUNT || (fx!=1 && fx!=-1) || !dj_wc || dj_jt || !bh_jc(i)) return;
    if(!sd_yx()) return;

    const DjPz *p=sd_fw(i);
    volatile DjJg *j=&dj_jg[i];
    j->ms=du_ms(p->bh);
    if(i!=DJ_LIFT && p->ms==0 && angle_mode(j->ms))
    {
        sd_pz[i]=*p;
        sd_pz[i].ms=j->ms;
        p=&sd_pz[i];
    }
    j->qs=-1;
    j->mb=-1;
    j->dh=-1;
    j->fh=-1;
    j->sl=0;
    j->zt=i==DJ_LIFT ? move_lift(j,fx) : move_angle(i,p,j,fx,new_gesture);
}
