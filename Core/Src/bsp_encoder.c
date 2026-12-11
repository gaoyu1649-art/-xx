#include "bsp_encoder.h"
#include "tim.h"

/* ---------------- 编码器方向符号（+1 = 读数与物理转向一致，-1 = 反了）----------------
   索引 = motor_id：1 = 右后  2 = 右前  3 = 左后  4 = 左前

   电机线接反时编码器必然跟着反；但也可以出现"只有编码器 A/B 相单独反"的情况，
   那时 PI 看到的转速是负的：
       error = target - actual = target + 实际转速  → 永远为正 → 输出顶死 → 那颗轮子一直满速跑
   现象就是"四个轮子里只有某一颗明显快"。

   实测（本车）：右后 读数反向，取 -1。
   验证方法：把表全填 +1，四轮给同一目标，看哪一颗明显更快/更疯，
              或者手转单轮看读数正负。 */
static const int8_t k_enc_sign[5] = { 0, +1, +1, -1, -1 };

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);   /* 1 = M1 (PA8/PA9) */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);   /* 2 = M2 (PB4/PB5) */
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);   /* 3 = M3 (PA0/PA1) */
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   /* 4 = M4 (PB6/PB7) —— 新板从 TIM8 迁过来 */
    /* 注：新板 TIM8 已改作 PWM（M1/M2 双路驱动），不再是编码器 */
    // HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
}

/* MG310: 13线，减速比 20.409，四倍频 → 轮子转一圈 1061 个脉冲。
   ⚠️ ENC_SAMPLE_S 必须和 PID_control 任务里的 osDelay 一致！
      换算：RPM = (cnt / 1061) × (60 / 采样周期秒数)
      10ms 时 = 5.655     5ms 时 = 11.31
      这里写成公式，改任务周期时只改 ENC_SAMPLE_S 一个数即可。 */
#define ENC_CPR        1061.0f    /* 轮子转一圈的脉冲数 */
#define ENC_SAMPLE_S   0.005f     /* 采样周期（秒）= PID_control 的 osDelay */

bool Encoder_StartCounters(void)      /* 遥控底盘层（dp.c）用的启动入口 */
{
    if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK) return false;
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) return false;
    if (HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL) != HAL_OK) return false;
    if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) return false;
    return true;
}

uint16_t Encoder_ReadCount(uint8_t motor_id)    /* 只读不清零，供调用方自行差分 */
{
    switch (motor_id) {
        case 1: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
        case 2: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
        case 3: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim5);
        case 4: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
        default: return 0;
    }
}

/**
 * @brief 读取速度并清零，返回 RPM
 * 必须在固定周期（5ms）调用一次！
 */
float Encoder_GetSpeed(uint8_t motor_id)
{
    int16_t cnt = 0;

    switch(motor_id) {
        case 1: cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim1); __HAL_TIM_SET_COUNTER(&htim1, 0); break;
        case 2: cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim3); __HAL_TIM_SET_COUNTER(&htim3, 0); break;
        case 3: cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim5); __HAL_TIM_SET_COUNTER(&htim5, 0); break;
        case 4: cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim4); __HAL_TIM_SET_COUNTER(&htim4, 0); break;
        default: break;
    }

    /* 最后乘方向符号：让"正指令 → 物理向前 → 读数为正"三者一致 */
    return (float)cnt * (60.0f / (ENC_CPR * ENC_SAMPLE_S)) * (float)k_enc_sign[motor_id];
}
// Created by Lenovo on 2026/11/16.
//