/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B2_Pin GPIO_PIN_0
#define B2_GPIO_Port GPIOA
#define A2_Pin GPIO_PIN_1
#define A2_GPIO_Port GPIOA
#define S5_Pin GPIO_PIN_4            /* 新板 S5 = PC4 */
#define S5_GPIO_Port GPIOC
#define S4_Pin GPIO_PIN_5            /* 新板 S4 = PC5 */
#define S4_GPIO_Port GPIOC
#define S3_Pin GPIO_PIN_0            /* 新板 S3 = PB0 */
#define S3_GPIO_Port GPIOB
#define S2_Pin GPIO_PIN_1            /* 新板 S2 = PB1 */
#define S2_GPIO_Port GPIOB
#define S1_Pin GPIO_PIN_2            /* 新板 S1 = PB2（=BOOT1，BOOT0=0 时无影响）*/
#define S1_GPIO_Port GPIOB
#define M3_Pin GPIO_PIN_10
#define M3_GPIO_Port GPIOB
#define M4_Pin GPIO_PIN_11
#define M4_GPIO_Port GPIOB
#define A4_Pin GPIO_PIN_6
#define A4_GPIO_Port GPIOC
#define B4_Pin GPIO_PIN_7
#define B4_GPIO_Port GPIOC
#define A1_Pin GPIO_PIN_8
#define A1_GPIO_Port GPIOA
#define B1_Pin GPIO_PIN_9
#define B1_GPIO_Port GPIOA
#define M2_Pin GPIO_PIN_15
#define M2_GPIO_Port GPIOA
#define M1_Pin GPIO_PIN_3
#define M1_GPIO_Port GPIOB
#define B3_Pin GPIO_PIN_4
#define B3_GPIO_Port GPIOB
#define A3_Pin GPIO_PIN_5
#define A3_GPIO_Port GPIOB
#define SERVO_Pin GPIO_PIN_2      /* 新板舵机总线 = USART2_TX (PA2)；旧板是 PB6，PB6 现在归 TIM4 编码器 */
#define SERVO_GPIO_Port GPIOA

/* ---- BMI088 双片选（新板 §3.3）----
   PA4 = CSB1（加速度计）、PA3 = CSB2（陀螺仪）
   ⚠️ CSB1/CSB2 哪个是加速度计，交接文档未确认（§12 待补项）。
      如果上电读 ID 不对，把下面两组对调即可，其他地方不用动。
   ⚠️ 板上这两个脚没有外部上拉，复位到 GPIO 初始化之间是浮空的，
      两个从机会同时驱动 MISO。所以 MX_GPIO_Init() 里必须【最先】把它们写成高。 */
#define IMU_CS_ACC_Pin          GPIO_PIN_4
#define IMU_CS_ACC_GPIO_Port    GPIOA
#define IMU_CS_GYR_Pin          GPIO_PIN_3
#define IMU_CS_GYR_GPIO_Port    GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */