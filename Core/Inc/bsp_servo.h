#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdbool.h>
#include <stdint.h>

enum { SERVO_CLAMP, SERVO_GANTRY, SERVO_LIFT, SERVO_AXIS_COUNT };

/* 一个轴的上电配置（目前只用到 ID；模式/行程等下放在 Arm_Init 的 boot[] 表里）*/
typedef struct {
    int servo_id;    /* 舵机 ID（0~254）*/
} ServoPz;

extern const ServoPz g_servo_params[SERVO_AXIS_COUNT];

/* 升降（360° 定时模式：P 是速度，T 是秒）*/
extern const unsigned lift_speed_p;      /* 满杆速度：P1500±这 个值 */
extern const unsigned lift_frame_s;      /* 发给舵机的 T：1 秒 */

void DelayMs(unsigned ms);
void Servo_BusInit(void);                               /* 创建舵机总线递归互斥锁（避免挂起调度器）*/
void Servo_USART2_IRQHandler(void);                     /* stm32f1xx_it.c 调用 */
bool Servo_SetMode(int id, int mode);                   /* #NNNPMODx! */
int  Servo_ReadMode(int id);                            /* #NNNPMOD!  */
int  Servo_ReadPosition(int id);                        /* #NNNPRAD!  */
bool Servo_RawMove(int id, int pulse, int duration);    /* #NNNPppppTtttt! */
bool Lift_Stop(void);                                   /* 升降 P1500 停 */

#endif /* BSP_SERVO_H */
