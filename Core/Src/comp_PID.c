#include "comp_PID.h"
#include <math.h>

PID_t pid_l1, pid_l2, pid_r1, pid_r2;
PID_t pid_yaw;
float target_rpm[4] = {0, 0, 0, 0};

void PID_Init(PID_t *pid) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_max = max;
}

void PID_InitParam(PID_t *pid, float p, float i, float d, float out_max) {
    pid->Kp = p;
    pid->Ki = i;
    pid->Kd = d;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_max = out_max;
}

float PID_Calc(PID_t *pid, float target_rpm, float actual_rpm) {
    float error = target_rpm - actual_rpm;
    pid->integral += error;
    if (pid->integral > 1000.0f) pid->integral = 1000.0f;
    if (pid->integral < -1000.0f) pid->integral = -1000.0f;

    pid->derivative =  error - pid->prev_error;

    float output = pid->Kp * error + pid->Ki * pid->integral + pid->Kd * (error - pid->prev_error);
    pid->prev_error = error;

    // 输出限幅
    if (output > pid->out_max) output = pid->out_max;
    if (output < -pid->out_max) output = -pid->out_max;

    return output;
}

/* 角度外环 PID（5ms 调用）：输出 omega，送给 Chassis_decode() 转成四轮目标 RPM */
float PID_CalcYaw(PID_t *pid, float target_deg, float actual_deg,
                  float gyro_dps, float deadband_deg, bool wrap_180) {
    float err = target_deg - actual_deg;

    if (wrap_180) {
        while (err >  180.0f) err -= 360.0f;
        while (err < -180.0f) err += 360.0f;
    }

    /* 死区内冻结积分（保留麦轮横移稳态偏航补偿，防止清零导致锯齿漂移），
       P 项置 0，D 项加 1°/s 角速度死区抑制静止噪声抖振 */
    if (fabsf(err) <= deadband_deg) {
        float d_term = (fabsf(gyro_dps) > 1.0f) ? (-gyro_dps) : 0.0f;
        pid->derivative = d_term;
        pid->prev_error = err;
        float out = YAW_PID_SIGN * (pid->Ki * pid->integral + pid->Kd * pid->derivative);
        if (out >  pid->out_max) out =  pid->out_max;
        if (out < -pid->out_max) out = -pid->out_max;
        return out;
    }

    /* 积分分离：仅在 ±15° 内积分，防大角度转动时积分饱和 */
    if (fabsf(err) < 15.0f) {
        pid->integral += err * 0.005f;
        if (pid->integral >  30.0f) pid->integral =  30.0f;
        if (pid->integral < -30.0f) pid->integral = -30.0f;
    } else {
        pid->integral = 0.0f;
    }


    pid->derivative = -gyro_dps;
    float raw_out = pid->Kp * err + pid->Ki * pid->integral + pid->Kd * pid->derivative;
    float out     = YAW_PID_SIGN * raw_out;

    if (out >  pid->out_max) out =  pid->out_max;
    if (out < -pid->out_max) out = -pid->out_max;

    pid->prev_error = err;
    return out;
}

void PID_reset(PID_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->derivative = 0.0f;
}

// Created by Lenovo on 2026/11/1.
//
