#pragma once
#include <stdint.h>
typedef struct { int unused; } UART_HandleTypeDef;
typedef struct { int Pin, Speed, Mode, Pull; } GPIO_InitTypeDef;
extern UART_HandleTypeDef huart1;
#define huart2 huart1
enum { HAL_OK, HAL_ERROR, GPIO_MODE_AF_OD, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH };
#define SERVO_Pin 64
#define SERVO_GPIO_Port ((void *)1)
#define __HAL_UART_CLEAR_OREFLAG(x) ((void)(x))
int HAL_HalfDuplex_EnableTransmitter(UART_HandleTypeDef *p);
int HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *p);
int HAL_UART_Transmit(UART_HandleTypeDef *p, uint8_t *s, uint16_t n, uint32_t wait);
int HAL_UART_Receive(UART_HandleTypeDef *p, uint8_t *s, uint16_t n, uint32_t wait);
void HAL_GPIO_Init(void *p, GPIO_InitTypeDef *g);
uint32_t HAL_GetTick(void);
