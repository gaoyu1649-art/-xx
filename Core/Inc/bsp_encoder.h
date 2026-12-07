#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

void Encoder_Init(void);
float Encoder_GetSpeed(uint8_t motor_id);
bool Encoder_StartCounters(void);
uint16_t Encoder_ReadCount(uint8_t motor_id);

#endif
