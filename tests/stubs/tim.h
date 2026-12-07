#pragma once
#include "usart.h"
typedef struct { uint32_t CCER, cnt, ccr[4]; } TestTim;
typedef struct { TestTim *Instance; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim5, htim8;
#define __HAL_AFIO_REMAP_SWJ_NOJTAG() ((void)0)
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->Instance->ccr[(c)/4] = (v))
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->cnt)
#define __HAL_TIM_SET_COUNTER(t,v) ((t)->Instance->cnt = (v))
enum { TIM_CHANNEL_1=0, TIM_CHANNEL_2=4, TIM_CHANNEL_3=8, TIM_CHANNEL_4=12, TIM_CHANNEL_ALL=60 };
enum { TIM_CCER_CC1P=2, GPIO_PIN_RESET=0, GPIO_PIN_SET=1, GPIOB=1,
       GPIO_PIN_12=4096, GPIO_PIN_13=8192, GPIO_PIN_14=16384, GPIO_PIN_15=32768 };
void HAL_GPIO_WritePin(int p, uint16_t pin, int v);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t c);
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t, uint32_t c);
