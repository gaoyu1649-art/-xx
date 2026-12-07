#include "car_radio.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

#define HC_CD 128

typedef struct {
    uint32_t sj;
    uint8_t z;
} Sj;

static Sj hc[HC_CD];
static volatile unsigned xr,dc;
static volatile bool dl;
static uint8_t js_z;
static RcRx jx;
static uint32_t qt_sj;

CarControl radio_control;
volatile uint32_t radio_frames;
volatile uint32_t radio_errors;

static void ks_js(void)
{
    if(huart2.RxState==HAL_UART_STATE_READY)
    {
        if(HAL_UART_Receive_IT(&huart2,&js_z,1)!=HAL_OK)
        {
            dl=true;
            radio_errors++;
        }
    }
}

void Radio_Start(void)
{
    taskENTER_CRITICAL();
    ks_js();
    taskEXIT_CRITICAL();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *ck)
{
    unsigned xy;
    if(ck!=&huart2) return;

    xy=xr+1;
    if(xy>=HC_CD) xy=0;

    if(xy==dc || ck->ErrorCode!=HAL_UART_ERROR_NONE)
    {
        dl=true;
        radio_errors++;
    }
    else
    {
        hc[xr].sj=HAL_GetTick();
        hc[xr].z=js_z;
        __DMB();
        xr=xy;
    }
    ks_js();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *ck)
{
    if(ck!=&huart2) return;
    dl=true;
    radio_errors++;
    ks_js();
}


CarControl Radio_Read(void)
{
    CarControl a;
    taskENTER_CRITICAL();
    a=radio_control;
    taskEXIT_CRITICAL();
    Control_CheckLink(&a,HAL_GetTick());
    return a;
}

void Radio_Poll(void)
{
    int i=0;
    while(i<HC_CD)
    {
        uint8_t z;
        uint32_t sj;

        taskENTER_CRITICAL();
        if(dl==true)
        {
            dc=xr;
            jx.used=0;
            dl=false;
        }
        if(xr==dc)
        {
            ks_js();
            taskEXIT_CRITICAL();
            break;
        }
        z=hc[dc].z;
        sj=hc[dc].sj;
        dc++;
        if(dc>=HC_CD) dc=0;
        taskEXIT_CRITICAL();

        //超时数据不要了
        if(HAL_GetTick()-sj>=RC_DIAOXIAN_MS)
        {
            jx.used=0;
            i++;
            continue;
        }
        if(jx.used>0)
        {
            if(sj-qt_sj>=RC_DIAOXIAN_MS)
                jx.used=0;
        }
        if(jx.used==0)
            qt_sj=sj;

        if(RcRx_Push(&jx,z,sj)==true)
        {
            if(HAL_GetTick()-sj<RC_DIAOXIAN_MS)
            {
                taskENTER_CRITICAL();
                Control_Accept(&radio_control,&jx.latest,sj);
                radio_frames++;
                taskEXIT_CRITICAL();
            }
        }
        i++;
    }

    taskENTER_CRITICAL();
    Control_CheckLink(&radio_control,HAL_GetTick());
    taskEXIT_CRITICAL();
}
