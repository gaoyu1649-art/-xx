//
// Created by Lenovo on 2026/11/16.
//

#ifndef __COMP_GRAYSCALE_H
#define __COMP_GRAYSCALE_H

#include "comp_state.h"
#include "main.h"

extern volatile uint8_t Gray;

void Gray_Init(void);
void  Gray_BiasReset(void);  // 清空两侧权重积分
void State_Judge(void);
void Motion_Judge(void);
float Gray_Omega(void);      // 返回底盘的旋转角速度

#endif
