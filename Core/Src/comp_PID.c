#include "comp_PID.h"

PID_t pid_l1, pid_l2, pid_r1, pid_r2;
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

void PID_reset(PID_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->derivative = 0.0f;
}

// Created by Lenovo on 2026/11/1.
//
