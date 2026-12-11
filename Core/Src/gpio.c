/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* ---- BMI088 双片选（PA4/PA3）：上电第一件事就写成高 ----
     板上这两个脚没有外部上拉，复位到 GPIO 初始化之间 CS 是浮空的，
     两个从机会同时驱动 MISO，首帧可能读错。CS 低有效。 */
  HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : PA4 PA3（BMI088 CSB1 / CSB2）*/
  GPIO_InitStruct.Pin = IMU_CS_ACC_Pin|IMU_CS_GYR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(IMU_CS_ACC_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin Output Level : PB12~PB15（旧板电机 DIR，现已不用，保持低）*/
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pins : S5_Pin S4_Pin  （新板都在 GPIOC：PC4 / PC5）*/
  GPIO_InitStruct.Pin = S5_Pin|S4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  /* ==================== 灰度五路：上拉（浮空默认 = 遇到黑）====================
     极性：bsp_grayscale.c 里"读到高电平就置位"，而置位 = 黑
           （全高 = 0x1F = All_Black，全低 = 0x00 = All_White）。

     所以配 PULLUP 之后：
       - 模块正常：白线输出低 → 读到低 → 该位为 0（白）✓
       - 模块没插 / 排线松 / 断线 → 引脚被上拉到高 → 五位全置位
         → Gray = 0x1F = All_Black = "遇到黑"

     即【浮空 = 遇到黑】，不会再在 0x00/0x1F 之间乱跳导致小车抽动。 */
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : S3_Pin S2_Pin S1_Pin  （新板都在 GPIOB：PB0 / PB1 / PB2）*/
  GPIO_InitStruct.Pin = S3_Pin|S2_Pin|S1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;      /* 同上：浮空默认遇到黑 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */