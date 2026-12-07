#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#include "main.h"

void Encoder_Init(void);
float Encoder_GetSpeed(uint8_t motor_id);

#endif
