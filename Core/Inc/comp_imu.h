//
// Created by Lenovo on 2026/11/18.
//

#ifndef CARROTCUP_COMP_IMU_H
#define CARROTCUP_COMP_IMU_H

#include <stdint.h>
#include <stdbool.h>

extern volatile float yaw_angle;
extern volatile float yaw_raw;      /* ⚠️ 头文件里只能 extern，定义放在 comp_imu.c */
extern volatile float yaw_at_lost;
extern volatile float imu_gz_real;  /* Z 轴角速度（°/s），供角度环微分先行使用 */
extern volatile uint8_t imu_ready;   /* 1 = 零偏校准完成，可以动车了 */
bool IMU_Calibrate(void);
void IMU_Update(void);
#endif //CARROTCUP_COMP_IMU_H
