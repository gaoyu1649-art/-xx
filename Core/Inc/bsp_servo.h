/**
  ******************************************************************************
  * @file    bsp_servo.h
  * @brief   舵机总线协议层（USART2 半双工，115200）
  ******************************************************************************
  *
  * 【协议要点】
  *   #NNNPppppTtttt!   NNN=ID(3位补零) pppp=P值(500~2500) tttt=T(4位补零)
  *   T 的单位随模式变化：
  *     角度模式 1~4 → T = 毫秒
  *     定圈模式 5/6 → T = 圈数
  *     定时模式 7/8 → T = 【秒】   ← 最容易踩的坑
  *
  *   设置模式 #NNNPMODx!  x=1..8，设置成功回 #OK! 或回显
  *   读位置   #NNNPRAD!   回包 #NNNP1500!
  *   读模式   #NNNPMOD!   回包 #NNNPMOD3!
  ******************************************************************************
  */

#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * 轴号 / 参数
 * ========================================================================== */

enum { SERVO_CLAMP, SERVO_GANTRY, SERVO_LIFT, SERVO_AXIS_COUNT };

/* 一个轴的上电配置 */
typedef struct {
    int servo_id;    /* 舵机 ID（0~254）*/
    int mode;        /* 工作模式：1~4 角度，5/6 定圈，7/8 定时。写 0 表示上电再读 */
    int pos_min;     /* P 值下限 */
    int pos_max;     /* P 值上限 */
    int step_deg;    /* 手动步进角度（度）*/
} ServoPz;

extern const ServoPz g_servo_params[SERVO_AXIS_COUNT];   /* 定义在 comp_servo.c */

/* 升降（360° 定时模式：P 是速度，T 是秒）*/
extern const unsigned lift_speed_p;      /* 满杆速度：P1500±这 个值 */
extern const unsigned lift_frame_s;      /* 发给舵机的 T：1 秒 */
extern const unsigned lift_frame_ms;     /* 对应毫秒，本地 Delay 用 */

/* ==========================================================================
 * 协议驱动
 * ========================================================================== */

void DelayMs(unsigned ms);

bool Servo_SetMode(int id, int mode);                   /* #NNNPMODx! */
int  Servo_ReadMode(int id);                            /* #NNNPMOD!  */
int  Servo_ReadPosition(int id);                        /* #NNNPRAD!  */
bool Servo_RawMove(int id, int pulse, int duration);    /* #NNNPppppTtttt! */

bool Lift_Drive(int direction);                         /* 升降 ±1 → 定时帧 */
bool Lift_Stop(void);                                   /* 升降 P1500 停 */

void Servo_USART2_IRQHandler(void);                     /* stm32f1xx_it.c 调用 */

#endif /* BSP_SERVO_H */
