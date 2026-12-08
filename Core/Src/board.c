#include "board.h"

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
