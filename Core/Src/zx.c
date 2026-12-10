#include "xc.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdlib.h>

#define CK_CD 96
#define CK_DENG 45u

typedef struct {
    uint32_t cs,fs,n,timeout;
    uint8_t z[24];
} CkJl;

volatile uint32_t ck_tj[4];
volatile CkJl ck_jl[DJ_AXIS_COUNT][3]; // 每轴的模式、位置、停止查询
volatile int ck_tan[5][3];
volatile uint8_t ck_tan_bm[32];
volatile uint32_t ck_tan_jd;
volatile bool ck_tan_wc;

#ifdef STM32F103xE
static volatile uint16_t ck_hf[256];
static volatile uint8_t ck_xr,ck_dc;
static volatile bool ck_dl;
volatile unsigned ck_uart_cuo;

void Servo_USART2_IRQHandler(void)
{
    uint32_t sr=USART2->SR;
    if((sr & (USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE))==0u)
        return;

    uint16_t z=(uint8_t)USART2->DR;
    if((sr & USART_SR_RXNE)!=0u) ck_tj[2]++;
    if((sr & (USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE))!=0u)
    {
        z|=0x100u;
        ck_uart_cuo++;
    }

    uint8_t xy=ck_xr+1u;
    if(xy==ck_dc)
    {
        ck_dl=true;
        ck_uart_cuo++;
        return;
    }

    if(ck_dl==true) ck_hf[ck_xr]=z|0x100u;
    else ck_hf[ck_xr]=z;
    ck_dl=false;
    ck_xr=xy;
}
#endif

void deng(unsigned ms)
{
    osDelay(ms);
}

static void sz(uint8_t *p, int z, int n)
{
    while(n>0)
    {
        n--;
        p[n]=(uint8_t)('0'+z%10);
        z=z/10;
    }
}

#ifndef STM32F103xE
static void hx(bool fa)
{
    GPIO_InitTypeDef g={0};
    g.Pin=SERVO_Pin;
    g.Speed=GPIO_SPEED_FREQ_HIGH;
    if(fa) g.Mode=GPIO_MODE_AF_OD;
    else
    {
        g.Mode=GPIO_MODE_INPUT;
        g.Pull=GPIO_PULLUP;
    }
    HAL_GPIO_Init(SERVO_GPIO_Port,&g);
}
#endif

static bool fs(uint8_t *s, int n, bool js, bool manual_motion)
{
    vTaskSuspendAll();
    if(manual_motion && (dj_jt || (dj_wc && !sd_yx())))
    {
        xTaskResumeAll();
        return false;
    }

    bool sent;
#ifdef STM32F103xE
    /* PA2 始终为开漏复用。总线空闲后发送，等最后一位完成立即切收。 */
    MODIFY_REG(USART2->CR1,USART_CR1_RE|USART_CR1_RXNEIE,USART_CR1_TE);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    ck_xr=0;
    ck_dc=0;
    ck_dl=false;
    HAL_Delay(1u);
    sent=(!manual_motion || sd_yx()) && HAL_UART_Transmit(&huart2,s,(uint16_t)n,8)==HAL_OK;

    uint32_t rx=USART_CR1_RE;
    if(sent && js) rx|=USART_CR1_RXNEIE;
    MODIFY_REG(USART2->CR1,USART_CR1_TE|USART_CR1_RXNEIE,rx);
#else
    hx(true);
    sent=HAL_HalfDuplex_EnableTransmitter(&huart2)==HAL_OK &&
         HAL_UART_Transmit(&huart2,s,(uint16_t)n,8)==HAL_OK;
    hx(false);
    if(sent && js) sent=HAL_HalfDuplex_EnableReceiver(&huart2)==HAL_OK;
#endif

    if(sent) ck_tj[0]++;
    else ck_tj[1]++;

    xTaskResumeAll();
    return sent;
}

static int du_p(const uint8_t *h, int n)
{
    int z=0;
    if(n!=10) return -1;
    if(h[4]!='P') return -1;

    for(int i=5;i<=8;i++)
    {
        if(h[i]<'0' || h[i]>'9') return -1;
        z=z*10+(h[i]-'0');
    }
    if(z>=500 && z<=2500) return z;
    return -1;
}

static int du_m(const uint8_t *h, int n)
{
    if(n==9)
    {
        if(memcmp(h+4,"MOD",3)==0)
        {
            if(h[n-2]>='1' && h[n-2]<='8')
                return h[n-2]-'0';
        }
    }
    else if(n==10)
    {
        if(memcmp(h+4,"PMOD",4)==0)
        {
            if(h[n-2]>='1' && h[n-2]<='8')
                return h[n-2]-'0';
        }
    }
    return -1;
}

static bool bao_ok(const uint8_t *h, int n, const uint8_t *s, const char *ml)
{
    if(strcmp(ml,"PDST")==0)
    {
        if(n==4 && memcmp(h,"#OK!",4)==0) return true;
        else return false;
    }

    if(n<6) return false;
    if(memcmp(h,s,4)!=0) return false;
    if(strcmp(ml,"PID")==0) return n==6 && h[4]=='P' && h[5]=='!';
    if(n==9 && memcmp(h,s,9)==0) return false;

    if(strcmp(ml,"PMOD")==0)
    {
        if(du_m(h,n)>=0) return true;
        else return false;
    }
    if(strcmp(ml,"PRAD")==0)
    {
        if(du_p(h,n)>=0) return true;
        else return false;
    }
    return true;
}

static int cx(int bh, const char *ml, uint8_t *hf, uint32_t sx)
{
    if(bh<0 || bh>254) return 0;

    volatile CkJl *jl=NULL;
    for(int i=0;i<3;i++)
    {
        if(dj_pz[i].bh==bh)
        {
            if(strcmp(ml,"PMOD")==0) jl=&ck_jl[i][0];
            if(strcmp(ml,"PRAD")==0) jl=&ck_jl[i][1];
            if(strcmp(ml,"PDST")==0) jl=&ck_jl[i][2];
        }
    }

    if(jl!=NULL)
    {
        jl->cs++;
        jl->fs=0;
        jl->n=0;
    }

    uint8_t s[]="#000PRAD!";
    size_t ml_len=strlen(ml);
    sz(s+1,bh,3);
    memcpy(s+4,ml,ml_len);
    s[4+ml_len]='!';
    if(fs(s,(int)(5+ml_len),true,false)==false)
        return 0;

    if(jl!=NULL) jl->fs=1;

    uint32_t ks=HAL_GetTick();
    int n=0,cd=0;
    while(HAL_GetTick()-ks<sx)
    {
        uint8_t z;
#ifdef STM32F103xE
        if(ck_dc==ck_xr)
        {
            deng(1);
            continue;
        }
        uint16_t b=ck_hf[ck_dc];
        ck_dc++;
        z=(uint8_t)b;
#else
        if(HAL_UART_Receive(&huart2,&z,1,3)!=HAL_OK)
            continue;
        ck_tj[2]++;
#endif

        if(jl!=NULL)
        {
            if(jl->n<sizeof(jl->z))
            {
                jl->z[jl->n]=z;
                jl->n++;
            }
        }
#ifdef STM32F103xE
        if((b & 0x100u)!=0u)
        {
            n=0;
            continue;
        }
#endif
        if(z=='#')
        {
            n=0;
        }
        else if(n==0 || n==CK_CD || z<' ' || z>'~')
        {
            n=0;
            continue;
        }

        hf[n]=z;
        n++;
        if(z=='!')
        {
            if(bao_ok(hf,n,s,ml)==true)
            {
                cd=n;
                break;
            }
            n=0;
        }
    }

#ifdef STM32F103xE
    USART2->CR1 &= ~USART_CR1_RXNEIE;
#endif
    if(cd>0) ck_tj[3]++;
    else if(jl!=NULL) jl->timeout++;
    return cd;
}

int du_ms(int bh)
{
    uint8_t h[CK_CD];
    int n=cx(bh,"PMOD",h,CK_DENG);
    int mode=du_m(h,n);
    if(mode<0) {
        deng(1u);
        n=cx(bh,"PMOD",h,CK_DENG);
        mode=du_m(h,n);
    }
    return mode;
}

int du_wz(int bh)
{
    uint8_t h[CK_CD];
    int n=cx(bh,"PRAD",h,CK_DENG);
    int position=du_p(h,n);
    if(position<0) {
        deng(2u);
        n=cx(bh,"PRAD",h,CK_DENG);
        position=du_p(h,n);
    }
    return position;
}

int du_voltage(int bh)
{
    uint8_t reply[CK_CD];
    int length=cx(bh,"PRTV",reply,25u);
    for(int i=4;i+3<length;i++) {
        if(reply[i]!='V') continue;
        int end=i+1,value=0,whole_digits=0,fraction_digits=0;
        bool decimal=false;
        while(end<length-1) {
            uint8_t ch=reply[end++];
            if(ch=='.' && !decimal && whole_digits) {
                decimal=true;
                continue;
            }
            if(ch<'0' || ch>'9' || whole_digits+fraction_digits>=3) return -1;
            value=value*10+(ch-'0');
            if(decimal) fraction_digits++;
            else whole_digits++;
        }
        if(decimal ? fraction_digits!=1 : whole_digits==0) return -1;
        if(!decimal && whole_digits<=2) value*=10;
        return value>=30 && value<=150 ? value : -1;
    }
    return -1;
}

bool fa_stop(int bh)
{
    uint8_t hf[CK_CD];
    return cx(bh,"PDST",hf,CK_DENG)>0;
}

static bool move_frame(int id, int pulse, int duration, bool manual_motion)
{
    uint8_t s[]="#000P0000T0000!";
    sz(s+1,id,3);
    sz(s+5,pulse,4);
    sz(s+10,duration,4);
    return fs(s,(int)(sizeof(s)-1),false,manual_motion);
}

bool fa_lift(int direction)
{
    if(direction!=1 && direction!=-1) return false;
    return move_frame(dj_pz[DJ_LIFT].bh,1500+(int)lift_speed_p*direction,(int)lift_frame_ms,true);
}

bool fa_lift_neutral(void)
{
    return move_frame(dj_pz[DJ_LIFT].bh,1500,1,false);
}

bool fa_axis_position(int axis,CarMode mode,int target,int duration)
{
    if(axis!=DJ_GANTRY && (axis!=DJ_CLAMP || mode!=CAR_ARM)) return false;
    const DjPz *p=&dj_pz[axis];
    if(target<p->xd || target>p->sd || duration<1 || duration>9999) return false;
    if(!arm_position_allowed(mode)) return false;
    return move_frame(p->bh,target,duration,false);
}

bool fa_clamp_enable(bool manual)
{
    if(!manual && !arm_position_allowed(CAR_ARM)) return false;
    uint8_t frame[]="#000PULR!";
    sz(frame+1,dj_pz[DJ_CLAMP].bh,3);
    return fs(frame,(int)(sizeof(frame)-1),false,manual);
}

bool fa_wz(int i, int dq, int wz)
{
    if(i<0 || i>=3 || dj_jt==true) return false;
    if(dj_wc==true && sd_yx()==false) return false;

    const DjPz *p=sd_fw(i);
    volatile DjJg *j=&dj_jg[i];
    int bz=dj_bz(p);

    if(j->zt!=DJ_YD || j->ms!=p->ms || bz==0) return false;
    if(p->bh<0 || p->bh>254) return false;
    if(p->xd<500 || p->sd>2500 || p->xd>=p->sd) return false;
    if(dq<p->xd || dq>p->sd) return false;
    if(wz<p->xd || wz>p->sd) return false;
    if(j->qs<p->xd || j->qs>p->sd) return false;
    if(wz!=j->mb && wz!=j->qs) return false;
    if(abs(wz-dq)>bz || abs(wz-j->qs)>bz) return false;

    return move_frame(p->bh,wz,(int)arm_step_ms[i],true);
}

void dj_tan(void)
{
    ck_tan_wc=false;
    ck_tan_jd=0;

    for(int i=0;i<32;i++) ck_tan_bm[i]=0;

    int i=0;
    while(i<=254)
    {
        uint8_t h[CK_CD];
        ck_tan_jd=(uint32_t)(i+1);

        uint32_t sx;
        if(i<5) sx=CK_DENG;
        else sx=32u;
        bool you=cx(i,"PID",h,sx)>0;

        int version_len=0;
        if(i<5 || !you) version_len=cx(i,"PVER",h,sx);
        if(version_len>0) you=true;

        if(i<5)
        {
            ck_tan[i][0]=version_len;
            deng(10);
            ck_tan[i][1]=du_ms(i);
            deng(10);
            ck_tan[i][2]=du_wz(i);
            if(ck_tan[i][1]>=0 || ck_tan[i][2]>=0) you=true;
        }
        if(you==true)
            ck_tan_bm[i/8] |= (uint8_t)(1u<<(i%8));
        deng(2);
        i++;
    }
    ck_tan_wc=true;
}
