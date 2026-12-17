#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "main.h"
#include <stdbool.h>

/* ==================== 电机编号 ↔ 物理轮位 ↔ 连接器 ====================
   编号的含义是【连接器号】，不是轮位。宏名里的 L1/L2/R1/R2 是历史遗留标签，
   保留不改（改名会波及 pid_l1/pid_r1、freertos.c、target_rpm[] 等一堆地方），
   但 L/R 只当名字看，**真正的对应关系以下表为准**。

   对应关系由 comp_chassis.c 的 Chassis_decode 推导确认（w = (L_X+L_Y)*omega）：
     标准麦轮逆运动学 —— 右前 = vx+vy+w，左前 = vx-vy-w，右后 = vx-vy+w，左后 = vx+vy-w

     target_rpm[] | 物理轮位 | Chassis_decode | PID 结构体 | 本宏      | 连接器 | 电机 IN1/IN2                    | 编码器
     -------------+----------+----------------+------------+-----------+--------+---------------------------------+-------
          [0]     |  右后    | vx - vy + w    |  pid_l1    | MOTOR_L1  |   1    | PC8 / PC9   (TIM8_CH3 / CH4)    |  TIM1
          [1]     |  右前    | vx + vy + w    |  pid_l2    | MOTOR_L2  |   2    | PC6 / PC7   (TIM8_CH1 / CH2)    |  TIM3
          [2]     |  左后    | vx + vy - w    |  pid_r1    | MOTOR_R1  |   3    | PB10 / PB11 (TIM2_CH3 / CH4)    |  TIM5
          [3]     |  左前    | vx - vy - w    |  pid_r2    | MOTOR_R2  |   4    | PA15 / PB3  (TIM2_CH1 / CH2)    |  TIM4

   新板是双路 PWM，没有独立的 DIR 引脚：IN1=PWM,IN2=0 正转；IN1=0,IN2=PWM 反转；双高=刹车。

   ⚠️ 改电机或编码器接线时，必须同时核对四件事：
      1) 本宏指向的连接器
      2) 该连接器实际插的是哪颗物理轮子
      3) bsp_motor.c 的 k_dir_sign[该连接器]（电机方向符号）
      4) bsp_encoder.c 的 k_enc_sign[该连接器]（编码器方向符号）
   错一个，闭环就会锁死单向或整车方向反常。
   ==================================================================== */

#define MOTOR_L1 1 // 连接器 1 → 物理【右后】（名字里的 L 是历史遗留）
#define MOTOR_L2 2 // 连接器 2 → 物理【右前】
#define MOTOR_R1 3 // 连接器 3 → 物理【左后】
#define MOTOR_R2 4 // 连接器 4 → 物理【左前】

extern volatile float vx;
extern volatile float vy;
extern volatile float omega;

void Motor_Brake(void);
void Motor_EmergencyBrake(void);   /* HardFault / 栈溢出 / Error_Handler 专用裸寄存器急刹 */
void Motor_Init(void);
void Motor_SetSpeed(uint8_t motor_id, float speed);

/* 供遥控/底盘层（dp.c）使用的直通 PWM 接口：
   绕过 k_dir_sign / 死区 / 80% 上限，duty 直接取 -100..+100。 */
bool Motor_StartPwm(void);

#endif
