//
// Created by Lenovo on 2026/11/1.
//
#ifndef C_CAN_0_PID_H
#define C_CAN_0_PID_H

#include <stdbool.h>

/* ⚠️ PID_Calc 里 `integral += error` 是按"每次调用"累加，没有乘 dt。
   任务周期 10ms → 5ms 后每秒调用次数翻倍，积分项每秒涨 2 倍。
   所以 ki 减半（0.2 → 0.1）保持每秒积分速度不变。
   kp 不是时间相关量，不用改。
   kd 乘的是"每次调用的误差增量"，周期减半后每拍增量也减半；
   现在 kd = 0 所以无影响，将来若启用 kd 需要翻倍。 */
#define kp 0.7f
#define ki 0.1f
#define kd 0.0f
#define max 100.0f


#define YAW_PID_SIGN      (-1.0f)
#define RC_YAW_KP         0.008f
#define RC_YAW_KI         0.0015f
#define RC_YAW_KD         0.008f
#define RC_YAW_OUT_MAX    0.8f
#define RC_YAW_DEADBAND   0.8f

typedef struct {
    float Kp, Ki, Kd;
    float integral;
    float prev_error;
    float derivative;
    float out_max;
} PID_t;

extern PID_t pid_l1, pid_l2, pid_r1, pid_r2;
extern PID_t pid_yaw;
extern float target_rpm[4];

void  PID_Init(PID_t *pid);
void  PID_InitParam(PID_t *pid, float p, float i, float d, float out_max);
float PID_Calc(PID_t *pid, float target_rpm, float actual_rpm);
float PID_CalcYaw(PID_t *pid, float target_deg, float actual_deg,
                  float gyro_dps, float deadband_deg, bool wrap_180);
void  Control_Loop(float target_position);
void  PID_reset(PID_t *pid);

#endif //C_CAN_0_PID_H
