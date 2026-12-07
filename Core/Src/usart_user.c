//
// Created by Lenovo on 2026/11/2.
//
#include <string.h>
#include "main.h"
#include "comp_state.h"
#include "usart.h"
#include "usart_user.h"

/* UART4 接收缓冲区（DMA 直接写入，不是 C 字符串，不要用 strlen） */
volatile char receive_message[RX_BUF_SIZE];
volatile char message[RX_BUF_SIZE];
volatile uint8_t vision_confirm   = 0;

/* UART4_RX 的 DMA 句柄（STM32F103 上 UART4_RX = DMA2_Channel3） */
DMA_HandleTypeDef hdma_uart4_rx;

/* ==================== UART4 接收 DMA 初始化 ====================
   CubeMX 生成的 HAL_UART_MspInit 里只配了时钟和 PC10/PC11，
   没有 DMA 也没有 NVIC，所以 HAL_UARTEx_ReceiveToIdle_DMA 会直接失败。
   这里手工补齐：DMA2_Channel3 + UART4_IRQn + DMA2_Channel3_IRQn。

   注意：必须在 MX_UART4_Init() 之后调用（HAL_UART_Init 会重置句柄）。 */
void UART4_Rx_DMA_Init(void)
{
    /* ---- DMA2 时钟（ADC1 用的是 DMA1，DMA2 之前没开过）---- */
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* ---- DMA 通道配置：外设 → 内存，单次传输 ---- */
    hdma_uart4_rx.Instance                 = DMA2_Channel3;
    hdma_uart4_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_uart4_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_uart4_rx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_uart4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart4_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_uart4_rx.Init.Mode                = DMA_NORMAL;
    hdma_uart4_rx.Init.Priority            = DMA_PRIORITY_HIGH;

    if (HAL_DMA_Init(&hdma_uart4_rx) != HAL_OK) {
        Error_Handler();
    }

    /* 把 DMA 句柄挂到 huart4 的接收方向 */
    __HAL_LINKDMA(&huart4, hdmarx, hdma_uart4_rx);

    /* ---- NVIC ----
       优先级 6 与 USART2 一致：数值 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)，
       中断里可以安全调用 FreeRTOS 的 FromISR 接口。 */
    HAL_NVIC_SetPriority(UART4_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);

    HAL_NVIC_SetPriority(DMA2_Channel3_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA2_Channel3_IRQn);
}

void UART4_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart4);
}

void DMA2_Channel3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_uart4_rx);
}

// 中断回调
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != &huart4) {
        return;
    }

    if (Size > 1u) {
        switch (receive_message[1]) {
            case 'n':
                system = Stop;
                motion = one;
                phase  = phase1;
                vision_confirm = 1;
                break;
            case 'w':
                system = Active;
                motion = two;
                phase  = phase1;
                vision_confirm = 1;
                break;
            case 'h':
                system = Stop;
                motion = three;
                phase  = phase1;
                vision_confirm = 1;
                break;
            case 'e':
                system = Stop;
                motion = none;
                phase  = phase2;
                break;
            case 'r':
                system = Active;
                motion = none;
                phase  = phase2;
                break;
            default:
                break;
        }
    }

    // 清掉残留字节
    for (uint16_t i = 0; i < RX_BUF_SIZE; i++) {
        receive_message[i] = 0;
    }

    // 重新接收
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)receive_message, RX_BUF_SIZE);
}
