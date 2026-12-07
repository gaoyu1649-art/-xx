//
// Created by Lenovo on 2026/11/2.
//

#ifndef C_COMBINE_0_USART_USER_H
#define C_COMBINE_0_USART_USER_H

#include "main.h"

#define RX_BUF_SIZE 100

extern volatile char receive_message[RX_BUF_SIZE];
extern volatile char message[RX_BUF_SIZE];
extern volatile uint8_t vision_confirm;

void UART4_Rx_DMA_Init(void);
void UART4_IRQHandler(void);
void DMA2_Channel3_IRQHandler(void);
#endif //C_COMBINE_0_USART_USER_H
