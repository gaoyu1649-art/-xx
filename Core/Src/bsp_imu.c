#include "bsp_imu.h"
#include "spi.h"
#include "main.h"

#define ACC_X_LSB       0x02u
#define ACC_SOFTRESET   0x0Fu
#define ACC_PMU_RANGE   0x10u
#define ACC_PMU_LPW     0x11u
#define GYR_RATE_LSB    0x02u
#define GYR_RANGE       0x0Fu
#define GYR_BW          0x10u
#define GYR_LPM1        0x11u   /* 电源模式：0x00=正常，0x80=suspend */
#define GYR_SOFTRESET   0x14u
#define RESET_CMD       0xB6u

/* BMI055 加速度计量程编码：0x03=±2g，0x05=±4g，0x08=±8g，0x0C=±16g */
#define ACC_RANGE_8G         0x08u

/* 陀螺量程编码 —— **这颗芯片用的是 BMI088 那套（和 BMI055 手册相反）**：
     0 = ±2000dps   1 = ±1000   2 = ±500   3 = ±250   4 = ±125
   之前按 BMI055 手册写 0x04 当成 ±2000，实际是 ±125 →
   灵敏度 262 LSB/dps，却按 16.4 换算，yaw 被放大 16 倍。
   这里改成写 0x00（真正的 ±2000），灵敏度 16.384 LSB/dps。 */
#define GYR_RANGE_2000DPS    0x00u

/* 写完量程后回读的值，调试器里 watch：
     imu_gyr_range_reg 应该是 0x04（±2000 dps）。
     如果读到 0x00，说明这次写没生效 → 陀螺停在默认 ±125 dps，
     这时换算系数要用 262.1 而不是 16.4，否则 yaw 会慢 16 倍。 */
volatile uint8_t imu_gyr_range_reg = 0xFF;

/* ---------------- 加速度计：写寄存器 ---------------- */
static void acc_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);
}

/* ---------------- 陀螺仪：写寄存器 ---------------- */
static void gyr_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
}

/* ---------------- 陀螺仪：读寄存器（单个） ---------------- */
static uint8_t gyr_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0x00u };
    uint8_t rx[2] = { 0, 0 };
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
    return rx[1];
}

/*
 * BMI055 初始化：配置量程和输出速率。
 * 陀螺仪必须配成 ±2000 dps，否则 comp_imu.c 里的 /16.4f 换算会错。
 */
void IMU_Init(void)
{
    /* 片选空闲必须是高（未选中） */
    /* 上电先把两个 CS 都拉高，避免两个从机同时驱动 MISO */
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
    HAL_Delay(5);

    /* ---- 陀螺仪：只配电源模式/量程/带宽，**不做软复位** ----
       之前这里先做了 0x14 ← 0xB6 软复位，结果复位后数据寄存器读出来是
       一个常数（yaw_angle 永远不动）。而诊断时 CHIP_ID 是在复位**之前**
       读到的（0x0F），说明 SPI 本身没问题 —— 所以嫌疑就在这个软复位上。
       去掉它，直接配置寄存器。 */
    gyr_write(GYR_LPM1, 0x00);            /* 正常模式（0x80 = suspend）*/
    HAL_Delay(5);
    gyr_write(GYR_RANGE, GYR_RANGE_2000DPS);
    HAL_Delay(5);
    gyr_write(GYR_BW, 0x02);
    HAL_Delay(10);

    /* 回读量程寄存器，确认这次写真的生效了（给 comp_imu 算换算系数用）*/
    imu_gyr_range_reg = gyr_read_reg(GYR_RANGE);

    /* ---- 加速度计：软复位 → ±8g → normal 模式 ---- */
    acc_write(ACC_SOFTRESET, RESET_CMD);
    HAL_Delay(50);
    acc_write(ACC_PMU_RANGE, ACC_RANGE_8G);
    HAL_Delay(5);
    acc_write(ACC_PMU_LPW, 0x00);
    HAL_Delay(5);
}

/* ---------------- 陀螺仪读数（无 dummy，数据从 rx[1] 开始）---------------- */
void IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t tx_buf[7] = { (uint8_t)(GYR_RATE_LSB | 0x80u), 0, 0, 0, 0, 0, 0 };
    uint8_t rx_buf[7];

    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 7, 100);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);

    *gx = (int16_t)((rx_buf[2] << 8) | rx_buf[1]);
    *gy = (int16_t)((rx_buf[4] << 8) | rx_buf[3]);
    *gz = (int16_t)((rx_buf[6] << 8) | rx_buf[5]);
}

/* ---------------- 加速度计读数（无 dummy，数据从 rx[1] 开始）---------------- */
void IMU_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t tx_buf[7] = { (uint8_t)(ACC_X_LSB | 0x80u), 0, 0, 0, 0, 0, 0 };
    uint8_t rx_buf[7];

    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 7, 100);
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);

    *ax = (int16_t)((rx_buf[2] << 8) | rx_buf[1]);
    *ay = (int16_t)((rx_buf[4] << 8) | rx_buf[3]);
    *az = (int16_t)((rx_buf[6] << 8) | rx_buf[5]);
}
//
// Created by Lenovo on 2026/11/18.
//