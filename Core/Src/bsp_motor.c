//#include "bsp_motor.h"
#include "bsp_motor.h"

#include "comp_PID.h"
#include "tim.h"

/* ==================== 新板：双路 PWM 驱动（AT8236）====================
   旧板（单边用法）：IN1 = GPIO 方向脚，IN2 = TIM2 PWM
   新板（双路用法）：IN1 和 IN2 都是 PWM 通道

   AT8236 真值表：
     IN1 = PWM, IN2 = 0     → 正转
     IN1 = 0,   IN2 = PWM   → 反转
     IN1 = 1,   IN2 = 1     → 主动刹车（双高）
     IN1 = 0,   IN2 = 0     → 输出关闭（滑行）

   两个方向都是"单边 PWM + 另一边常低"，PWM 低电平期间桥臂关闭 → 慢衰减，
   所以两个方向的起转门槛【一致】，死区补偿统一用一个 MIN_DUTY。

   驱动 IC ↔ 定时器通道（新板网表）：
     M1 (U6)  PC8 = TIM8_CH3 (IN1), PC9 = TIM8_CH4 (IN2)
     M2 (U9)  PC6 = TIM8_CH1 (IN1), PC7 = TIM8_CH2 (IN2)
     M3 (U2)  PB10 = TIM2_CH3 (IN1), PB11 = TIM2_CH4 (IN2)
     M4 (U5)  PA15 = TIM2_CH1 (IN1), PB3  = TIM2_CH2 (IN2)

   ⚠️ motor_id ↔ 驱动 IC 假设是 1→M1, 2→M2, 3→M3, 4→M4，
      并且 M1..M4 就装在 bsp_motor.h 表格里 id 1..4 对应的物理轮位上。
      装车后哪颗轮子方向反了：先查接线，再动 k_dir_sign。
   ==================================================================== */

#define MOTOR_MAX_DUTY    80.0f
#define MIN_DUTY          10.0f
#define MAG_DEAD          7.0f      // 速度死区

// 索引 = motor_id：1 = 右后  2 = 右前  3 = 左后  4 = 左前
static const int8_t k_dir_sign[5] = { 0, +1, +1, -1, -1 };

static void Motor_PwmWrite(TIM_HandleTypeDef *htim, uint32_t ch, float duty)    // 底层：给某一路通道写占空比
{
    if (duty < 0.0f)   duty = 0.0f;
    if (duty > 100.0f) duty = 100.0f;
    __HAL_TIM_SET_COMPARE(htim, ch, (uint16_t)(duty + 0.5f));
}

static void Motor_Out(uint8_t motor_id, float in1, float in2)           // 电机输出
{
    switch (motor_id)
    {
        case MOTOR_L1:  /* M1 = TIM8_CH3 / TIM8_CH4 */
            Motor_PwmWrite(&htim8, TIM_CHANNEL_3, in1);
            Motor_PwmWrite(&htim8, TIM_CHANNEL_4, in2);
            break;
        case MOTOR_L2:  /* M2 = TIM8_CH1 / TIM8_CH2 */
            Motor_PwmWrite(&htim8, TIM_CHANNEL_1, in1);
            Motor_PwmWrite(&htim8, TIM_CHANNEL_2, in2);
            break;
        case MOTOR_R1:  /* M3 = TIM2_CH3 / TIM2_CH4 */
            Motor_PwmWrite(&htim2, TIM_CHANNEL_3, in1);
            Motor_PwmWrite(&htim2, TIM_CHANNEL_4, in2);
            break;
        case MOTOR_R2:  /* M4 = TIM2_CH1 / TIM2_CH2 */
            Motor_PwmWrite(&htim2, TIM_CHANNEL_1, in1);
            Motor_PwmWrite(&htim2, TIM_CHANNEL_2, in2);
            break;
        default:
            break;
    }
}

void Motor_Init(void)         // 初始化
{
    (void)Motor_StartPwm();

    Motor_SetSpeed(MOTOR_L1, 0);
    Motor_SetSpeed(MOTOR_L2, 0);
    Motor_SetSpeed(MOTOR_R1, 0);
    Motor_SetSpeed(MOTOR_R2, 0);
}

bool Motor_StartPwm(void)     // 启动 8 路 PWM，失败返回 false
{
    const uint32_t ch[] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};

    for (unsigned i = 0; i < 4; i++) {
        Motor_PwmWrite(&htim2, ch[i], 0.0f);
        Motor_PwmWrite(&htim8, ch[i], 0.0f);
    }
    for (unsigned i = 0; i < 4; i++) {
        if (HAL_TIM_PWM_Start(&htim2, ch[i]) != HAL_OK ||
            HAL_TIM_PWM_Start(&htim8, ch[i]) != HAL_OK) return false;
    }
    return true;
}

void Motor_WritePwm(uint8_t motor_id, int duty)   // 直通 PWM（遥控底盘层用）
{
    if ((motor_id < 1u) || (motor_id > 4u)) return;
    if (duty >  100) duty =  100;
    if (duty < -100) duty = -100;

    Motor_Out(motor_id, duty > 0 ? (float)duty : 0.0f, duty < 0 ? (float)(-duty) : 0.0f);
}

void Motor_Brake(void)
{
    Motor_Out(MOTOR_L1, 100.0f, 100.0f);
    Motor_Out(MOTOR_L2, 100.0f, 100.0f);
    Motor_Out(MOTOR_R1, 100.0f, 100.0f);
    Motor_Out(MOTOR_R2, 100.0f, 100.0f);

    PID_reset(&pid_l1); PID_reset(&pid_l2);
    PID_reset(&pid_r1); PID_reset(&pid_r2);
}

void Motor_SetSpeed(uint8_t motor_id, float speed)
{
    if ((motor_id < 1u) || (motor_id > 4u)) return;         // 越界保护

    if (speed >  MOTOR_MAX_DUTY) speed =  MOTOR_MAX_DUTY;   // 转速上限
    if (speed < -MOTOR_MAX_DUTY) speed = -MOTOR_MAX_DUTY;

    speed *= (float)k_dir_sign[motor_id];                   // 方向修正

    float mag = (speed >= 0.0f) ? speed : -speed;

    if (mag < MAG_DEAD) {
        Motor_Out(motor_id, 100.0f, 100.0f);        //指令接近 0 主动刹车。
        return;
    }

    // 慢衰减：duty 从MIN_DUTY线性放大到 100%
    float duty = MIN_DUTY + mag * (100.0f - MIN_DUTY) / 100.0f;

    if (speed > 0.0f) {
        Motor_Out(motor_id, duty, 0.0f);
    } else {
        Motor_Out(motor_id, 0.0f, duty);
    }
}
// Created by Lenovo on 2026/11/16.
//
