#include "comp_chassis.h"

#define WHEEL_RADIUS 0.026f
#define L_X 0.10f    // 轴距的一半，单位：米（根据车体实际量）
#define L_Y 0.122f    // 轮距的一半，单位：米（根据车体实际量）
#define PI 3.1415926535f

// 综合换算系数：把车体线速度 (m/s) 转换为轮子转速 (RPM)
// RPM = (V / R) * (60 / 2PI)
#define V_TO_RPM (60.0f / (2.0f * PI * WHEEL_RADIUS))

void Chassis_decode(float vx, float vy, float omega, float *wheel_rpm)
{
    // 叠加系数 K
    float k = (L_X + L_Y) * omega;

    float v_l1 = vx + vy + k; // 右前
    float v_l2 = vx - vy - k; // 左前
    float v_r1 = vx - vy + k; // 右后
    float v_r2 = vx + vy - k; // 左后

    // 2. 转换为 RPM 输出
    wheel_rpm[0] = v_l1 * V_TO_RPM;
    wheel_rpm[1] = v_l2 * V_TO_RPM;
    wheel_rpm[2] = v_r1 * V_TO_RPM;
    wheel_rpm[3] = v_r2 * V_TO_RPM;
}

// Created by Lenovo on 2026/11/16.
//
