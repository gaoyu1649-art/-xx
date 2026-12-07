//
// Created by Lenovo on 2026/11/1.
//
#ifndef C_CAN_0_PID_H
#define C_CAN_0_PID_H

#include <stdbool.h>
#include <stdint.h>

int pid_bu(float *jf, int wc, uint32_t dt, int xx, int sx, bool fk, bool hy);
#endif //C_CAN_0_PID_H
