#include "car_radio.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

enum { RX_SIZE = 128 };
typedef struct {
    uint32_t tick;
    uint8_t byte;
} Sample;

static Sample ring[RX_SIZE];
static volatile unsigned head, tail; // UART 中断写 head，接收任务写 tail
static volatile bool gap;
static uint8_t rx_byte;
static RcRx parser;
static uint32_t rx_restarted_at;
/* 上电默认进入【遥控行驶】模式（CAR_DRIVE）。
   CarMode 枚举里 CAR_AUTO = 0，所以不初始化的话零初值会让车一上电就循迹。
   注意：Control_Speed() 还要求 connected 为真（收到过遥控帧）才输出，
   所以没开遥控器时车不会动，是安全的。 */
CarControl radio_control = { .mode = CAR_DRIVE };
volatile uint32_t radio_frames, radio_errors, radio_rx_restarts;

static void arm_rx(void)
{
    if (huart5.RxState == HAL_UART_STATE_READY) (void)HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
}

void Radio_Start(void)
{
    rx_restarted_at=HAL_GetTick();
    arm_rx();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart5) return;
    unsigned next = (head + 1u) % RX_SIZE;
    if (next == tail || uart->ErrorCode != HAL_UART_ERROR_NONE) {
        gap = true;
        radio_errors++;
    } else {
        ring[head] = (Sample){HAL_GetTick(), rx_byte};
        __DMB();
        head = next;
    }
    arm_rx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart5) return;
    gap = true;
    radio_errors++;
    arm_rx();
}

void Radio_Poll(void)
{
    for (unsigned n = 0; n < RX_SIZE; n++) {
        taskENTER_CRITICAL();
        if (gap) {
            tail = head;
            parser.used = 0;
            gap = false;
        }
        if (head == tail) {
            arm_rx();
            taskEXIT_CRITICAL();
            break;
        }
        Sample sample = ring[tail];
        tail = (tail + 1u) % RX_SIZE;
        taskEXIT_CRITICAL();

        if (RcRx_Push(&parser, sample.byte, sample.tick) && HAL_GetTick() - sample.tick < 1000u) {
            taskENTER_CRITICAL();
            Control_Accept(&radio_control, &parser.latest, sample.tick);
            radio_frames++;
            taskEXIT_CRITICAL();
        }
    }
    taskENTER_CRITICAL();
    uint32_t now=HAL_GetTick();
    Control_CheckLink(&radio_control,now);
    if(!radio_control.connected && now-rx_restarted_at>=RC_DIAOXIAN_MS) {
        rx_restarted_at=now;
        /* USART5 只用中断接收，失联时丢掉残帧并重新挂接 RX 中断。 */
        (void)HAL_UART_AbortReceive(&huart5);
        __HAL_UART_CLEAR_OREFLAG(&huart5);
        tail=head;
        parser.used=0;
        gap=false;
        radio_rx_restarts++;
        arm_rx();
    }
    taskEXIT_CRITICAL();
}

CarControl Radio_Read(void)
{
    taskENTER_CRITICAL();
    CarControl copy = radio_control;
    taskEXIT_CRITICAL();
    Control_CheckLink(&copy, HAL_GetTick());
    return copy;
}

bool Radio_TakeArmHome(void)
{
    taskENTER_CRITICAL();
    Control_CheckLink(&radio_control, HAL_GetTick());
    bool requested=radio_control.mode==CAR_ARM && radio_control.arm_home_requested;
    radio_control.arm_home_requested=false;
    taskEXIT_CRITICAL();
    return requested;
}
