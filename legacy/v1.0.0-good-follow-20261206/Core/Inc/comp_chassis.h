#ifndef __COMP_CHASSIS_H
#define __COMP_CHASSIS_H

#include "main.h"

void Chassis_decode(float vx, float vy, float omega, float *wheel_rpm);
void Motor_reset(void);

#endif
