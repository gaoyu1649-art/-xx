#include "xc.h"
#include "comp_PID.h"
#include <stdlib.h>

#define YQ 1061
enum { TARGET_RPM_PER_SECOND=360, STARTUP_PWM_ASSIST=8 };

volatile int lun_rpm[4],yk_target_rpm[4];
volatile int pid_gz;
volatile bool pid_ting;

static float jf[4];                   // 四个逻辑轮的积分 PWM 修正
static int fang[4],gl[4];              // 上次目标旋向和滤波轮速
static uint32_t qd[4],gz[4],fgz[4],tb[4]; // 起动、堵转、反转、限速计时（ms）
static CarMode qian_ms=CAR_STOP;
static int qian_lx;
static int drive_target_millirpm, drive_direction;

static void lun_du_rpm(uint32_t dt)
{
    int i=0;
    while(i<4)
    {
        if(dt>0u && dt<=80u)
            lun_rpm[i]=(int)(lun_js[i]*60000/(YQ*(int)dt));
        else
            lun_rpm[i]=0;
        yk_target_rpm[i]=0;
        i++;
    }
}

void lun_kh(int zb[4], uint32_t dt)
{
    lun_du_rpm(dt);
    if(zb[0]==0 && zb[1]==0 && zb[2]==0 && zb[3]==0)
        pid_ting=false;
    if(pid_ting==true)
    {
        for(int i=0;i<4;i++) zb[i]=0;
    }
    qian_ms=CAR_STOP;
    qian_lx=0;
    drive_target_millirpm=0;
}

void lun_pid(int zb[4], int bc[4], uint32_t dt, CarMode ms, int yaw_rpm)
{
    bool you=false;
    bool hy=false,zx=false,xj=false,huan=false;
    int lx=0;
    int mb,tb_mb,man;
    uint32_t fan_deng=120u;
    if(ms==CAR_DRIVE) fan_deng=250u;

    for(int i=0;i<4;i++){
        if(zb[i]!=0) you=true;
    }
    if(you==false) pid_ting=false;
    if(you==true && dt>80u){
        pid_ting=true;
        pid_gz=9;
    }

    if(ms==CAR_DRIVE && dp_hy(zb)==true) hy=true;
    if(ms==CAR_DRIVE && dp_zhix(zb)==true) zx=true;
    if(ms==CAR_AUTO && you==true) xj=true;

    if(hy==true) lx=2;
    else if(zx==true) lx=1;
    else if(xj==true) lx=3;
    else lx=0;

    if(lx!=qian_lx || ms!=qian_ms) huan=true;

    mb=abs(zb[0])*4;
    if(xj==true)
    {
        for(int i=1;i<4;i++){
            if(abs(zb[i])*4 > mb) mb=abs(zb[i])*4;
        }
    }
    tb_mb=mb;
    man=mb;

    lun_du_rpm(dt);

    //先算一遍滤波和限速
    for(int i=0;i<4;i++)
    {
        int rpm=lun_rpm[i];
        int fx=0;
        if(zb[i]>0) fx=1;
        else if(zb[i]<0) fx=-1;

        if(fx==0 || fx!=fang[i] || huan==true)
        {
            gl[i]=hy && fx!=0 ? rpm : 0;
            tb[i]=0;
        }
        else
        {
            gl[i]=(gl[i]+rpm)/2;
        }

        int lun_mb=abs(zb[i])*4;
        if(lx!=0 && !hy && lun_mb>0)
        {
            int sj=gl[i]*fx;
            if(sj<0) sj=0;
            int sx;
            int dian=zb[i]*lun_pz[i].df;
            dp_jb(dian,false,&sx);
            if(zx==true) sx=ZX_ZB_SX;

            int sc=lun_zb[lun_pz[i].sc-1]*lun_pz[i].df*fx;
            int yu=36;
            if(zx && sj<12) yu=56;
            int shang=(sj+yu)*mb/lun_mb;
            if(tb_mb>shang) tb_mb=shang;

            if(huan==false && fx==fang[i] && qd[i]>=120u && sj>=12 && sc>=sx-1 && sj+8<lun_mb)
            {
                tb[i]=200;
            }
            else
            {
                if(tb[i]>dt) tb[i]=tb[i]-dt;
                else tb[i]=0;
            }

            if(tb[i]>0u && sj>=12)
            {
                shang=sj*mb/lun_mb;
                if(man>shang) man=shang;
            }
        }
    }
    if(tb_mb>man+8) tb_mb=man+8;

    if(hy || zx) {
        int direction=zb[0]>0 ? 1 : -1;
        if(huan || direction!=drive_direction) drive_target_millirpm=0;
        drive_direction=direction;
        if(dt<=80u) {
            drive_target_millirpm+=(int)(dt*TARGET_RPM_PER_SECOND);
            int limit=tb_mb*1000;
            if(drive_target_millirpm>limit) drive_target_millirpm=limit;
        } else {
            drive_target_millirpm=0;
        }
        tb_mb=drive_target_millirpm/1000;
    } else {
        drive_target_millirpm=0;
    }

    if(hy) {
        /* 先给航向修正留出轮速，再收横移速度；四轮保持原方向。 */
        if(tb_mb>STRAFE_MAX_RPM) tb_mb=STRAFE_MAX_RPM;
        int yaw_limit=tb_mb*3/4;
        if(yaw_limit>STRAFE_YAW_MAX_RPM) yaw_limit=STRAFE_YAW_MAX_RPM;
        if(yaw_rpm>yaw_limit) yaw_rpm=yaw_limit;
        if(yaw_rpm< -yaw_limit) yaw_rpm=-yaw_limit;
        int room=STRAFE_WHEEL_MAX_RPM-abs(yaw_rpm);
        if(tb_mb>room) tb_mb=room;
    }

    for(int i=0;i<4;i++)
    {
        int fx=0;
        if(zb[i]>0) fx=1;
        else if(zb[i]<0) fx=-1;

        if(lx!=0 && mb>0)
            yk_target_rpm[i]=zb[i]*4*tb_mb/mb;
        else
            yk_target_rpm[i]=zb[i]*4;
        if(hy) yk_target_rpm[i]+=(i<2 ? -yaw_rpm : yaw_rpm);
        bc[i]=0;

        if(fx==0 || pid_ting==true || huan==true || fx!=fang[i])
        {
            jf[i]=0;
            qd[i]=0;
            gz[i]=0;
            fgz[i]=0;
            fang[i]=fx;
        }
        else
        {
            int sc=lun_zb[lun_pz[i].sc-1]*lun_pz[i].df*fx;
            if(sc>0)
            {
                if(qd[i]<fan_deng) qd[i]=qd[i]+dt;

                int sj=gl[i]*fx;
                int target=abs(yk_target_rpm[i]);
                bool stall_check=hy ? target>=16 : abs(zb[i])>=8;
                bool fan=false;
                bool bu_dong=false;
                if(lun_rpm[i]*fx < -25) fan=true;
                if(lun_js[i]==0) bu_dong=true;
                if(hy && stall_check && sj<=8) bu_dong=true;

                if(qd[i]>=fan_deng && fan==true)
                {
                    fgz[i]=fgz[i]+dt;
                    if(fgz[i]>=180u){ pid_ting=true; pid_gz=i+5; }
                }
                else fgz[i]=0;

                if(qd[i]>=120u && !fan && bu_dong && stall_check && sc>=35)
                {
                    gz[i]=gz[i]+dt;
                    if(gz[i]>=700u){ pid_ting=true; pid_gz=i+1; }
                }
                else gz[i]=0;

                int sx;
                int jb;
                if(hy)
                {
                    jb=dp_strafe_jb(target);
                    sx=LUN_ZB_SX;
                }
                else if(zx)
                {
                    jb=dp_zx_jb(zb[i]*lun_pz[i].df);
                    sx=ZX_ZB_SX;
                }
                else
                {
                    jb=dp_jb(zb[i]*lun_pz[i].df,false,&sx);
                }

                int bc_s=sx-jb;
                if(hy==false && zx==false && bc_s>12) bc_s=12;

                int bc_x=-20;
                if(hy==true) bc_x=-60;
                else if(zx==true || xj==true) bc_x=-35;
                if(bc_x < 1-jb) bc_x=1-jb;

                int wc=target-sj;
                bool yx_jf=false;
                if(sj>8) yx_jf=true;
                if((hy==true || zx==true) && wc>0) yx_jf=true;
                bc[i]=pid_bu(&jf[i],wc,dt,bc_x,bc_s,yx_jf,lx!=0);

                int lun_man=man;
                if(xj==true && mb>0) lun_man=man*abs(zb[i])*4/mb;
                if(man<mb && sj>lun_man+4)
                {
                    int cha=(sj-lun_man-4)/2;
                    if(cha>12) cha=12;
                    bc[i]=bc[i]-cha;
                    if(bc[i]<bc_x) bc[i]=bc_x;
                }

                int qb=3;
                uint32_t qd_sx=120u;
                if(hy==true){
                    qb=8;
                    qd_sx=STRAFE_BREAKAWAY_MS;
                }
                else if(zx==true){
                    qb=8;
                    qd_sx=180u;
                }
                if(lx!=0 && (!hy || stall_check) && abs(zb[i])>=qb &&
                   qd[i]<qd_sx && sj>=0 && sj<12 && wc>=10)
                {
                    int assist=hy || zx ? STARTUP_PWM_ASSIST : bc_s;
                    if(assist>bc_s) assist=bc_s;
                    if(bc[i]<assist) bc[i]=assist;
                }
                if(hy && stall_check && abs(zb[i])<STRAFE_LOW_COMMAND &&
                   qd[i]<STRAFE_BREAKAWAY_MS && wc>0 && sj<18)
                {
                    /* 只补还没起转的轮子，接近低速目标时逐步撤掉辅助。 */
                    int assist=STRAFE_BREAKAWAY_PWM-jb;
                    if(sj>8) assist-=(sj-8)/2;
                    if(assist>bc_s) assist=bc_s;
                    if(bc[i]<assist) bc[i]=assist;
                }
            }
        }
    }

    if(pid_ting==true)
    {
        for(int i=0;i<4;i++){
            zb[i]=0;
            bc[i]=0;
        }
    }
    qian_ms=ms;
    qian_lx=lx;
}

/* ==================== 底盘 PID 单轴内核（原 comp_PID.c，carrotcup-20261208）====================
   队友的 comp_PID.c 已被循迹（PID_Calc/target_rpm）占用，同名文件职责完全不同，
   所以把这一支并进 pid.c 内部，避免两个 comp_PID.c 打架。
   参数前缀 yk_ 是为了不和 comp_PID.h 里的 kp/ki 宏撞名。 */
static const float yk_kp     = 0.22f;
static const float yk_ki     = 0.45f;
static const float yk_kp_closed_accel=0.40f;
static const float yk_kp_closed_decel=0.36f;
static const float yk_ki_closed_accel=0.72f;
static const float yk_ki_closed_decel=0.68f;

int pid_bu(float *jf, int wc, uint32_t dt, int xx, int sx, bool fk, bool hy)
{
    float p,bc,jf_x,k;

    if(hy==true)
        p=(wc>0 ? yk_kp_closed_accel : yk_kp_closed_decel)*wc;
    else
        p=yk_kp*wc;

    bc=p+*jf;

    if(hy==true) jf_x=-30.0f;
    else jf_x=-10.0f;
    if(jf_x<(float)xx) jf_x=(float)xx;

    k=yk_ki;
    if(hy==true)
    {
        k=wc<0 ? yk_ki_closed_decel : yk_ki_closed_accel;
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
