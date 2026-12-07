#include "bsp_grayscale.h"
#include "stm32f1xx_hal_gpio.h"

uint8_t Gray_GetState(void)
{
    uint8_t Gray = 0;
    // 遇到黑线输出低电平
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_SET) Gray |= (1 << 4); // S1 (最右)
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET) Gray |= (1 << 3); // S2
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_5) == GPIO_PIN_SET) Gray |= (1 << 2); // S3 (中间)
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4) == GPIO_PIN_SET) Gray |= (1 << 1); // S4
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) Gray |= (1 << 0); // S5 (最左)

    return Gray;
}//
// Created by Lenovo on 2026/11/11.
//
