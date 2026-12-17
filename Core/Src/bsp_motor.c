//#include "bsp_motor.h"
#include "bsp_motor.h"

#include "comp_PID.h"
#include "tim.h"

#define MOTOR_MAX_DUTY    80.0f
#define MIN_DUTY          10.0f
#define MAG_DEAD          7.0f      // 速度死区

// 索引 = motor_id：1 = 右后  2 = 右前  3 = 左后  4 = 左前
static const int8_t k_dir_sign[5] = { 0, +1, +1, -1, -1 };
volatile float vx                     = 0.0f;
volatile float vy                     = 0.0f;
volatile float omega                  = 0;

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

void Motor_Brake(void)
{
    vx = 0.0f;
    vy = 0.0f;
    omega = 0.0f;

    Motor_Out(MOTOR_L1, 100.0f, 100.0f);
    Motor_Out(MOTOR_L2, 100.0f, 100.0f);
    Motor_Out(MOTOR_R1, 100.0f, 100.0f);
    Motor_Out(MOTOR_R2, 100.0f, 100.0f);

    PID_reset(&pid_l1); PID_reset(&pid_l2);
    PID_reset(&pid_r1); PID_reset(&pid_r2);
}

void Motor_EmergencyBrake(void)
{
    /* 故障兜底：不碰浮点、HAL 锁或 RTOS，直接写 TIM2/TIM8 比较寄存器双高刹车 */
    if (RCC->APB1ENR & RCC_APB1ENR_TIM2EN) {
        TIM2->CCR1 = 100u;
        TIM2->CCR2 = 100u;
        TIM2->CCR3 = 100u;
        TIM2->CCR4 = 100u;
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM8EN) {
        TIM8->CCR1 = 100u;
        TIM8->CCR2 = 100u;
        TIM8->CCR3 = 100u;
        TIM8->CCR4 = 100u;
    }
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
