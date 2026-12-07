#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

/* ==================== 电机编号 ↔ 物理轮位 ↔ 连接器 ====================
   编号的含义是【连接器号】，不是轮位。宏名里的 L1/L2/R1/R2 是历史遗留标签，
   保留不改（改名会波及 pid_l1/pid_r1、freertos.c、target_rpm[] 等一堆地方），
   但 L/R 只当名字看，**真正的对应关系以下表为准**。

   对应关系由 comp_chassis.c 的 Chassis_decode 推导确认：

     target_rpm[] 下标 | 物理轮位 | Chassis_decode 公式 | PID 结构体 | 本宏      | 连接器 | DIR 引脚 | PWM 通道 | 编码器
     ------------------+----------+---------------------+------------+-----------+--------+----------+----------+-------
          [0]          |  右前    |  vx + vy + k        |  pid_l1    | MOTOR_L1  |   1    |  PB15    | TIM2_CH2 |  TIM1
          [1]          |  左前    |  vx - vy - k        |  pid_l2    | MOTOR_L2  |   2    |  PB14    | TIM2_CH1 |  TIM5
          [2]          |  右后    |  vx - vy + k        |  pid_r1    | MOTOR_R1  |   3    |  PB13    | TIM2_CH3 |  TIM3
          [3]          |  左后    |  vx + vy - k        |  pid_r2    | MOTOR_R2  |   4    |  PB12    | TIM2_CH4 |  TIM8

   ⚠️ 改电机或编码器接线时，必须同时核对四件事：
      1) 本宏指向的连接器
      2) 该连接器实际插的是哪颗物理轮子
      3) bsp_motor.c 的 k_dir_sign[该连接器]（电机方向符号）
      4) bsp_encoder.c 的 k_enc_sign[该连接器]（编码器方向符号）
   三者错一个，闭环就会锁死单向或整车方向反常。
   ==================================================================== */

#define MOTOR_L1 1 // 右前
#define MOTOR_L2 2 // 左前
#define MOTOR_R1 3 // 右后
#define MOTOR_R2 4 // 左后

void Motor_Brake(void);
void Motor_Init(void);
void Motor_SetSpeed(uint8_t motor_id, float speed);
bool Motor_StartPwm(void);
void Motor_WritePwm(uint8_t motor_id, int duty);

#endif
