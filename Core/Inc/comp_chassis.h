#ifndef __COMP_CHASSIS_H
#define __COMP_CHASSIS_H

#include "main.h"

/* 底盘速度缩放：遥控出来的 vx/vy/omega 统一乘这个再解算 */
#define SPEED_SCALE   2.0f

void Chassis_decode(float vx, float vy, float omega, float *wheel_rpm);


#endif
