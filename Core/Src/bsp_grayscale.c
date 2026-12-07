#include "bsp_grayscale.h"
#include "stm32f1xx_hal_gpio.h"

uint8_t Gray_GetState(void)
{
    uint8_t Gray = 0;

    /* 遇到黑线输出低电平，所以读到 SET 才置位 */
    if (HAL_GPIO_ReadPin(S1_GPIO_Port, S1_Pin) == GPIO_PIN_SET) Gray |= (1 << 4); // S1 (最右)
    if (HAL_GPIO_ReadPin(S2_GPIO_Port, S2_Pin) == GPIO_PIN_SET) Gray |= (1 << 3); // S2
    if (HAL_GPIO_ReadPin(S3_GPIO_Port, S3_Pin) == GPIO_PIN_SET) Gray |= (1 << 2); // S3 (中间)
    if (HAL_GPIO_ReadPin(S4_GPIO_Port, S4_Pin) == GPIO_PIN_SET) Gray |= (1 << 1); // S4
    if (HAL_GPIO_ReadPin(S5_GPIO_Port, S5_Pin) == GPIO_PIN_SET) Gray |= (1 << 0); // S5 (最左)

    return Gray;
}//
// Created by Lenovo on 2026/11/11.
//
