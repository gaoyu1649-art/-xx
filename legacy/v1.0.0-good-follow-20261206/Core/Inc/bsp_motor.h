#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "main.h"

#define MOTOR_L1 1 // 左前
#define MOTOR_L2 2 // 左后
#define MOTOR_R1 3 // 右前
#define MOTOR_R2 4 // 右后

void Motor_Init(void);
void Motor_SetSpeed(uint8_t motor_id, float speed);

/* 四路立即刹车：IN1=1，IN2 占空比 100% → (1,1) 绕组短路制动。
   和 Motor_SetSpeed(id, 0) 效果相同，但不受 PID 任务 10ms 节拍限制，
   在当前拍就能把车刹住（遇到黑线/需要硬停时用）。 */
void Motor_Brake(void);

#endif
