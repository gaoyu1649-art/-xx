//#include "bsp_motor.h"
#include "bsp_motor.h"

#include "comp_PID.h"
#include "tim.h"

/* ==================== 转速上限（保护）====================
   不管 PID 算出多少，这里都是最后一道闸：|speed| 先被夹到这个值，
   再换算成占空比。所以四个轮子永远不会超过这个占空比。

   取值要注意 AT8236 的起转门槛（交接包实测）：
     强方向约 15% 就能转，弱方向要 50% 左右才转得动
   所以：
     - 设 60 → 两个方向都能转，但把满速砍掉 40%（推荐先这样）
     - 设 30 → 更安全，但**反转会转不动**（低于 50% 门槛），只在循迹不倒退时用
   调稳之后再往 80~100 放。 */
/* 转速上限（占空比硬夹）。原来是 80%（饱和保护），现在取消，放到 100%
   —— 即 PID 输出可以直接给到满占空比。
   注意：满占空比时没有调节余量，PID 会更容易饱和/过冲；
   电池电压下降时也会更明显地掉速。要恢复保护改回 80.0f 即可。 */
#define MOTOR_MAX_DUTY    100.0f

/* ---------------- 死区补偿（数值取自交接包同款车实测）----------------
   AT8236 只把 PWM 接在 IN2，导致两个方向的起转门槛差 2.5 倍：
     强方向（OUT 常低，驱动↔刹车）约 15% 就能转
     弱方向（OUT 常高，驱动↔滑行）要 50% 才转得动

   这里按"符号翻转之后落在哪条支路"取门槛：
     speed > 0 → DIR=1, CCR=100-duty → 慢衰减 → 用 MIN_DUTY_SLOW
     speed < 0 → DIR=0, CCR=duty     → 快衰减 → 用 MIN_DUTY_FAST

   ⚠️ 这样写的好处：左右轮的接线差异（k_dir_sign）和"倒车循迹"都被自动覆盖。
      本车倒着走时 PID 输出以负值为主，左侧落在快衰减（弱）支路、
      右侧（k_dir_sign=-1 翻成正）落在慢衰减（强）支路，
      两条支路各用各自的 15% / 50% 门槛，左右才能对等地起转。 */
#define MIN_DUTY_SLOW   10.0f   /* speed > 0 支路（慢衰减，强）：15→10 允许更慢的速度 */
#define MIN_DUTY_FAST   50.0f   /* speed < 0 支路（快衰减，弱） */

/* ---------------- 方向符号（+1 = 与基准同向，-1 = 接反了）----------------
   索引 = motor_id：1 = 左前  2 = 左后  3 = 右前  4 = 右后

   ⚠️ 电机线接反时，编码器必然也跟着读反。所以只要在这里取反，
      "正指令 → 物理向前 → 编码器读正" 三者就一致了，闭环才收敛。
      只改电机线不改这里（或反过来），PI 会发散、轮子锁死在满速倒转。

   实测（本车）：左前 / 左后 两颗倒转，取 -1；右前 / 右后 正常。
   验证方法：把这张表全填 +1，四轮给同一个正目标（如 30），
             看哪几颗是倒转的，把那几颗改成 -1。 */

/* ==================== 板子转 90° 后的接线变更 ====================
   索引仍然是【连接器号 1/2/3/4】，但现在每个连接器驱动的轮子变了：

     连接器 1 → 左后      连接器 2 → 右后
     连接器 3 → 左前      连接器 4 → 右前
   （对应 bsp_motor.h 里的 MOTOR_L1=3 / L2=1 / R1=4 / R2=2）

   推导：需要的符号 k = P(连接器 DIR 极性) × W(电机绕线极性)
     · 由旧表 {+1,+1,-1,-1} 反推：四个连接器 DIR 极性相同（P 全为 +1）
     · 左右电机镜像安装，绕线极性相反：左侧 W=+1、右侧 W=-1
     ⇒ 新表 = 该连接器上现在插的那颗电机的 W：

        连接器 1 ← 左后电机（左, W=+1）→ +1   （和原来一样）
        连接器 2 ← 右后电机（右, W=-1）→ -1   ← 翻转
        连接器 3 ← 左前电机（左, W=+1）→ +1   ← 翻转
        连接器 4 ← 右前电机（右, W=-1）→ -1   （和原来一样）

   验证：架空，vx=0.1 / omega=0 / vy=0，四轮应该都朝【前】。
         哪一颗反了就翻那一格。 */
static const int8_t k_dir_sign[5] = { 0, -1, +1, -1, +1 };

void Motor_Init(void)
{
    // 开启 TIM2 四路 PWM 输出
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    // 初始速度为 0（= 刹车，见下面的说明）
    Motor_SetSpeed(MOTOR_L1, 0);
    Motor_SetSpeed(MOTOR_L2, 0);
    Motor_SetSpeed(MOTOR_R1, 0);
    Motor_SetSpeed(MOTOR_R2, 0);
}


void Motor_reset(void) {
    //PID重置
    PID_reset(&pid_l1);
    PID_reset(&pid_l2);
    PID_reset(&pid_r1);
    PID_reset(&pid_r2);
    //刹车
    Motor_SetSpeed(MOTOR_L1, 0);
    Motor_SetSpeed(MOTOR_L2, 0);
    Motor_SetSpeed(MOTOR_R1, 0);
    Motor_SetSpeed(MOTOR_R2, 0);
}

/* 四路立即刹车（不经 PID、不等 10ms 节拍）
   AT8236 真值表：IN1=1 + IN2=100% 恒高 → (1,1) = 刹车 */
void Motor_Brake(void)
{
    /* IN1 全部拉高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);   /* M1 左前 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);   /* M2 左后 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);   /* M3 右前 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);   /* M4 右后 */

    /* IN2（PWM 脚）占空比 100%（ARR=99，写 100 即恒高）*/
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 100);     /* M1 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 100);     /* M2 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 100);     /* M3 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 100);     /* M4 */

    PID_reset(&pid_l1); PID_reset(&pid_l2);
    PID_reset(&pid_r1); PID_reset(&pid_r2);
}//

/*
 * speed: -100.0 ~ 100.0
 *
 * 本车 TB6612 是「2 线用法」：PWMA 常接高，AIN1 = DIR 脚，AIN2 = PWM 脚。
 * 真值表（PWMA = 高）：
 *   IN1=1, IN2=0 -> 满速正转       IN1=1, IN2=1 -> 刹车
 *   IN1=0, IN2=1 -> 满速反转       IN1=0, IN2=0 -> 停止
 *
 * 也就是说 PWM 脚的高电平占空比其实是「刹车占比」：
 *   正转: DIR = 1，占空比 = 100 - 转速
 *   反转: DIR = 0，占空比 = 转速
 * 转速 = 0 时 -> DIR = 1、占空比 = 100 -> 全程刹车 -> 真正停止。
 */
void Motor_SetSpeed(uint8_t motor_id, float speed)
{
    if ((motor_id < 1u) || (motor_id > 4u)) return;   /* 越界保护 */

    /* 转速上限：硬夹，PID 输出再大也越不过去 */
    if (speed >  MOTOR_MAX_DUTY) speed =  MOTOR_MAX_DUTY;
    if (speed < -MOTOR_MAX_DUTY) speed = -MOTOR_MAX_DUTY;

    /* 方向符号修正：之后 speed > 0 一律等于"车往前" */
    speed *= (float)k_dir_sign[motor_id];

    uint16_t      pwm_duty;
    GPIO_PinState dir;
    float         mag = (speed >= 0.0f) ? speed : -speed;

    if (mag < 7.0f) {
        /* 指令接近 0：一律刹车，不做死区补偿。

             慢衰减 15%，快衰减 50%
           拐弯时内侧轮的目标会反复穿过 0，指令符号每拍翻一次，
           占空比就在 16% 和 51% 之间跳 —— 这是"拐弯抖动"的直接原因。
           加大这个死区，小幅指令不再来回翻方向，抖动就没了。
           正常循迹时 PID 输出在 20%~80%，远大于 5，不受影响。 */
        dir      = GPIO_PIN_SET;               /* IN1=1 + IN2=100% → (1,1) 刹车 */
        pwm_duty = 100u;
    } else if (speed > 0.0f) {
        /* 慢衰减：duty 从 15% 起步，按指令线性放大到 100% */
        float duty = MIN_DUTY_SLOW + mag * (100.0f - MIN_DUTY_SLOW) / 100.0f;
        dir      = GPIO_PIN_SET;               /* IN1 = 1，CCR 是"刹车占比" */
        pwm_duty = (uint16_t)(100.0f - duty + 0.5f);
    } else {
        /* 快衰减：duty 从 50% 起步，按指令线性放大到 100% */
        float duty = MIN_DUTY_FAST + mag * (100.0f - MIN_DUTY_FAST) / 100.0f;
        dir      = GPIO_PIN_RESET;             /* IN1 = 0，CCR 就是 duty */
        pwm_duty = (uint16_t)(duty + 0.5f);
    }

    switch (motor_id)
    {
        case MOTOR_L1: // M1: PWM=PB3(CH2), DIR=PB15
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, dir);
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_duty);
            break;
        case MOTOR_L2: // M2: PWM=PA15(CH1), DIR=PB14
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, dir);
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_duty);
            break;
        case MOTOR_R1: // M3: PWM=PB10(CH3), DIR=PB13
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, dir);
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm_duty);
            break;
        case MOTOR_R2: // M4: PWM=PB11(CH4), DIR=PB12
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, dir);
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pwm_duty);
            break;
        default:break;
    }
}

// Created by Lenovo on 2026/11/16.
//
