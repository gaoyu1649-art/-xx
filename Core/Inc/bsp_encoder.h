#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#include "main.h"
#include <stdbool.h>

void Encoder_Init(void);
float Encoder_GetSpeed(uint8_t motor_id);

/* 供遥控/底盘层（dp.c）使用的增量计数接口：
   Encoder_ReadCount 只读不清零，由调用方自己差分。 */
bool Encoder_StartCounters(void);
uint16_t Encoder_ReadCount(uint8_t motor_id);

#endif
