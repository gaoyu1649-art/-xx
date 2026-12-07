#include "board.h"
#include "xc.h"
#include "bsp_grayscale.h"
#include "comp_chassis.h"
#include "comp_grayscale.h"

uint8_t Board_Gray_GetState(void);
void Board_Chassis_decode(float vx, float vy, float omega, float *rpm);
void App_GrayState_Detect(const CarControl *car, uint32_t now, int zb[4]);

volatile uint8_t Gray_Raw;
volatile uint8_t gray_white = 0x1f;

uint8_t Gray_GetState(void)
{
    Gray_Raw = Board_Gray_GetState();
    return Gray_Raw ^ gray_white;
}

void Motion_Judge(void)
{
    if (Gray == 4) Gray_BiasReset();
}

void Chassis_decode(float vx, float vy, float omega, float *rpm)
{
    float m[4];
    Board_Chassis_decode(vx, vy, omega, m);
    // 共享仓库按 M1～M4，底盘按左前、左后、右前、右后。
    rpm[0] = m[1];
    rpm[1] = m[3];
    rpm[2] = m[0];
    rpm[3] = m[2];
}

void GrayState_Detect(const CarControl *car, uint32_t now, int zb[4])
{
    if (car->mode == CAR_AUTO && system == Stop) {
        CarControl idle = *car;
        idle.mode = CAR_STOP;
        idle.stick.keys = 0;
        App_GrayState_Detect(&idle, now, zb);
        for (int i = 0; i < 4; i++) zb[i] = 0;
        return;
    }
    App_GrayState_Detect(car, now, zb);
}

#ifdef STM32F103xE
#include "bsp_imu.h"
#include "comp_imu.h"
#include "cmsis_os.h"
#include "usart.h"
#include "usart_user.h"

static void inputs(void *arg)
{
    (void)arg;
    IMU_Init();
    IMU_Calibrate();
    for (;;) {
        if (huart4.RxState == HAL_UART_STATE_READY) {
            HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)receive_message, RX_BUF_SIZE);
        }
        IMU_Update();
        osDelay(5);
    }
}

void Board_StartInputs(void)
{
    const osThreadAttr_t attr = {.name = "imu", .stack_size = 1024, .priority = osPriorityBelowNormal};
    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)receive_message, RX_BUF_SIZE);
    if (!osThreadNew(inputs, NULL, &attr)) Error_Handler();
}
#endif
