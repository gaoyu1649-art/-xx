//
// Created by Lenovo on 2026/11/18.
//

#ifndef CARROTCUP_BSP_IMU_H
#define CARROTCUP_BSP_IMU_H
#include <stdint.h>

void IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz);
void IMU_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);

/* 初始化：配置陀螺量程（±2000 dps）和加速度计量程 */
void IMU_Init(void);

#endif //CARROTCUP_BSP_IMU_H
