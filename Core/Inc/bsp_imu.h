//
// Created by Lenovo on 2026/11/18.
//
#ifndef CARROTCUP_BSP_IMU_H
#define CARROTCUP_BSP_IMU_H

#include <stdint.h>
#include <stdbool.h>

extern volatile uint8_t  imu_chip_id;    /* 陀螺 CHIP_ID（正常为 0x0F）*/
extern volatile uint8_t  imu_fault;      /* 1 = IMU 通信或初始化异常 */
extern volatile uint32_t imu_spi_errors; /* 累计 SPI 传输失败次数 */

bool IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz);
bool IMU_Init(void);

#endif //CARROTCUP_BSP_IMU_H
