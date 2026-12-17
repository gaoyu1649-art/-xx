#include "bsp_servo.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdlib.h>

#define CK_CD 96
#define CK_DENG 45u

typedef struct {
    uint32_t cs,ServoBus_Transact,n,timeout;
    uint8_t z[24];
} CkJl;

volatile uint32_t ck_tj[4];
volatile CkJl ck_jl[SERVO_AXIS_COUNT][3]; // 每轴的模式、位置、停止查询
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

static osMutexId_t servo_bus_mutex = NULL;

void Servo_BusInit(void)
{
    if (servo_bus_mutex == NULL) {
        static const osMutexAttr_t attr = {
            .name      = "servo_bus",
            .attr_bits = osMutexRecursive | osMutexPrioInherit,
        };
        servo_bus_mutex = osMutexNew(&attr);
    }
}

static bool servo_bus_lock(uint32_t timeout_ms)
{
    if (servo_bus_mutex == NULL || osKernelGetState() != osKernelRunning) {
        return true;
    }
    return osMutexAcquire(servo_bus_mutex, timeout_ms) == osOK;
}

static void servo_bus_unlock(void)
{
    if (servo_bus_mutex != NULL && osKernelGetState() == osKernelRunning) {
        (void)osMutexRelease(servo_bus_mutex);
    }
}

void DelayMs(unsigned ms)
{
    /* ⚠️ CMSIS 的 osDelay 不检查调度器状态，直接 vTaskDelay。
       调度器没启动时 vTaskDelay 会用 pxCurrentTCB = NULL 去操作链表 → BusFault。
       所以这里自己兜一层：没跑起来就忙等。 */
    if (osKernelGetState() == osKernelRunning) {
        osDelay(ms);
    } else {
        HAL_Delay(ms);
    }
}

static void FormatDecimal(uint8_t *p, int z, int n)
{
    while(n>0)
    {
        n--;
        p[n]=(uint8_t)('0'+z%10);
        z=z/10;
    }
}

static bool ServoBus_Transact(uint8_t *s, int n, bool js, bool manual_motion)
{
    (void)manual_motion;   /* 权限检查已删除：任何调用都放行 */

    /* 使用递归互斥锁串行化 USART2 访问，避免 vTaskSuspendAll 阻塞 PID / 循迹 / IMU 调度 */
    if (!servo_bus_lock(60u)) {
        ck_tj[1]++;
        return false;
    }

    bool sent = false;
#ifdef STM32F103xE
    /* PA2 始终为开漏复用。总线空闲后发送，等最后一位完成立即切收。 */
    MODIFY_REG(USART2->CR1,USART_CR1_RE|USART_CR1_RXNEIE,USART_CR1_TE);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    ck_xr=0;
    ck_dc=0;
    ck_dl=false;
    DelayMs(1u);
    sent=HAL_UART_Transmit(&huart2,s,(uint16_t)n,8)==HAL_OK;

    uint32_t rx=USART_CR1_RE;
    if(sent && js) rx|=USART_CR1_RXNEIE;
    MODIFY_REG(USART2->CR1,USART_CR1_TE|USART_CR1_RXNEIE,rx);
#endif

    if(sent) ck_tj[0]++;
    else ck_tj[1]++;

    servo_bus_unlock();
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

static int ServoBus_Query(int bh, const char *ml, uint8_t *hf, uint32_t sx)
{
    if(bh<0 || bh>254) return 0;

    if (!servo_bus_lock(80u)) return 0;

    volatile CkJl *jl=NULL;
    for(int i=0;i<3;i++)
    {
        if(g_servo_params[i].servo_id==bh)
        {
            if(strcmp(ml,"PMOD")==0) jl=&ck_jl[i][0];
            if(strcmp(ml,"PRAD")==0) jl=&ck_jl[i][1];
            if(strcmp(ml,"PDST")==0) jl=&ck_jl[i][2];
        }
    }

    if(jl!=NULL)
    {
        jl->cs++;
        jl->ServoBus_Transact=0;
        jl->n=0;
    }

    uint8_t s[]="#000PRAD!";
    size_t ml_len=strlen(ml);
    FormatDecimal(s+1,bh,3);
    memcpy(s+4,ml,ml_len);
    s[4+ml_len]='!';
    if(ServoBus_Transact(s,(int)(5+ml_len),true,false)==false) {
        servo_bus_unlock();
        return 0;
    }

    if(jl!=NULL) jl->ServoBus_Transact=1;

    uint32_t ks=HAL_GetTick();
    int n=0,cd=0;
    while(HAL_GetTick()-ks<sx)
    {
        uint8_t z;
#ifdef STM32F103xE
        if(ck_dc==ck_xr)
        {
            DelayMs(1);
            continue;
        }
        uint16_t b=ck_hf[ck_dc];
        ck_dc++;
        z=(uint8_t)b;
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
    servo_bus_unlock();
    return cd;
}

/* ==================== 设置工作模式：#NNNPMODx! ====================
   x = 1/2  270° 顺/逆时针
   x = 3/4  180° 顺/逆时针
   x = 5/6  360° 定圈 顺/逆时针
   x = 7/8  360° 定时 顺/逆时针

   ⚠️ 不校验回包：有的固件回 #NNNPMODx!，有的只回 #NNN!。
      设完用 Servo_ReadMode() 读回确认（见 Arm_Init）。*/
bool Servo_SetMode(int id, int mode)
{
    if(id<0 || id>254 || mode<1 || mode>8) return false;
    uint8_t s[]="#000PMOD0!";
    FormatDecimal(s+1,id,3);
    s[8]=(uint8_t)((char)('0'+mode));
    return ServoBus_Transact(s,(int)(sizeof(s)-1),false,false);
}

int Servo_ReadMode(int bh)
{
    uint8_t h[CK_CD];
    int n=ServoBus_Query(bh,"PMOD",h,CK_DENG);
    int mode=du_m(h,n);
    if(mode<0) {
        DelayMs(1u);
        n=ServoBus_Query(bh,"PMOD",h,CK_DENG);
        mode=du_m(h,n);
    }
    return mode;
}

int Servo_ReadPosition(int bh)
{
    uint8_t h[CK_CD];
    int n=ServoBus_Query(bh,"PRAD",h,CK_DENG);
    int position=du_p(h,n);
    if(position<0) {
        DelayMs(2u);
        n=ServoBus_Query(bh,"PRAD",h,CK_DENG);
        position=du_p(h,n);
    }
    return position;
}

static bool Servo_SendMoveFrame(int id, int pulse, int duration, bool manual_motion)
{
    uint8_t s[]="#000P0000T0000!";

    /* ⚠️ 这里只是保证帧里 P/T 各是 4 位数字（0~9999），
       不是行程限位 —— 舵机实际能走多远由它的工作模式和机械止档决定。 */
    if (pulse    < 0) pulse    = 0;
    if (pulse    > 9999) pulse = 9999;
    if (duration < 0) duration = 0;
    if (duration > 9999) duration = 9999;

    FormatDecimal(s+1,id,3);
    FormatDecimal(s+5,pulse,4);
    FormatDecimal(s+10,duration,4);
    return ServoBus_Transact(s,(int)(sizeof(s)-1),false,manual_motion);
}

/* 原始位置帧：#NNNPppppTtttt!（不做权限/范围检查，给上电初始化用）
   必须放在 Servo_SendMoveFrame 之后，否则隐式声明会类型冲突。 */
bool Servo_RawMove(int id, int pulse, int duration)
{
    return Servo_SendMoveFrame(id,pulse,duration,false);
}

bool Lift_Stop(void)
{
    /* 速度 0 就是停，T 给 1 秒即可（定时模式单位是秒）*/
    return Servo_SendMoveFrame(g_servo_params[SERVO_LIFT].servo_id,1500,1,false);
}

