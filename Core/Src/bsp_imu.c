#include "bsp_imu.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"

#define ACC_SOFTRESET   0x0Fu
#define ACC_PMU_RANGE   0x10u
#define ACC_PMU_LPW     0x11u
#define GYR_CHIP_ID_REG 0x00u
#define GYR_CHIP_ID_VAL 0x0Fu
#define GYR_RATE_LSB    0x02u
#define GYR_RANGE       0x0Fu
#define GYR_BW          0x10u
#define GYR_LPM1        0x11u   /* 电源模式：0x00=正常，0x80=suspend */
#define RESET_CMD       0xB6u

/* BMI055 加速度计量程编码：0x03=±2g，0x05=±4g，0x08=±8g，0x0C=±16g */
#define ACC_RANGE_8G         0x08u

/* 陀螺量程编码 —— **这颗芯片用的是 BMI088 那套（和 BMI055 手册相反）**：
     0 = ±2000dps   1 = ±1000   2 = ±500   3 = ±250   4 = ±125
   之前按 BMI055 手册写 0x04 当成 ±2000，实际是 ±125 →
   灵敏度 262 LSB/dps，却按 16.4 换算，yaw 被放大 16 倍。
   这里改成写 0x02（±500dps），灵敏度 65.536 LSB/dps。 */
#define GYR_RANGE_500DPS     0x02u   /* 2 = ±500dps → 65.5 LSB/dps，噪声比 ±2000 低 4 倍 */

volatile uint8_t  imu_gyr_range_reg = 0xFFu;
volatile uint8_t  imu_chip_id       = 0x00u;
volatile uint8_t  imu_fault         = 0u;
volatile uint32_t imu_spi_errors    = 0u;

static void imu_delay_ms(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning) {
        osDelay(ms);
    } else {
        HAL_Delay(ms);
    }
}

/* ---------------- 加速度计：写寄存器 ---------------- */
static bool acc_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);
    if (st != HAL_OK) {
        imu_spi_errors++;
        return false;
    }
    return true;
}

/* ---------------- 陀螺仪：写寄存器 ---------------- */
static bool gyr_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
    if (st != HAL_OK) {
        imu_spi_errors++;
        return false;
    }
    return true;
}

/* ---------------- 陀螺仪：读寄存器（单个） ---------------- */
static bool gyr_read_reg(uint8_t reg, uint8_t *out)
{
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0x00u };
    uint8_t rx[2] = { 0, 0 };
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 50);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
    if (st != HAL_OK) {
        imu_spi_errors++;
        *out = 0xFFu;
        return false;
    }
    *out = rx[1];
    return true;
}

/*
 * BMI055/BMI088 初始化：校验陀螺 CHIP_ID 与 SPI 通信，再配置量程和输出速率。
 * 返回 true 表示通信与量程回读均正常；false 表示异常（imu_fault = 1）。
 */
bool IMU_Init(void)
{
    /* 片选空闲必须是高（未选中），避免两个从机同时驱动 MISO */
    HAL_GPIO_WritePin(IMU_CS_ACC_GPIO_Port, IMU_CS_ACC_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);
    imu_delay_ms(5u);

    uint8_t chip_id = 0x00u;
    uint8_t range   = 0xFFu;
    bool ok = true;

    ok &= gyr_read_reg(GYR_CHIP_ID_REG, &chip_id);
    imu_chip_id = chip_id;

    /* ---- 陀螺仪：只配电源模式/量程/带宽，**不做软复位** ---- */
    ok &= gyr_write(GYR_LPM1, 0x00u);            /* 正常模式（0x80 = suspend）*/
    imu_delay_ms(5u);
    ok &= gyr_write(GYR_RANGE, GYR_RANGE_500DPS);
    imu_delay_ms(5u);
    ok &= gyr_write(GYR_BW, 0x02u);
    imu_delay_ms(10u);

    /* 回读量程寄存器，确认通信与配置有效（给 comp_imu 算换算系数用）*/
    ok &= gyr_read_reg(GYR_RANGE, &range);
    imu_gyr_range_reg = range;

    /* ---- 加速度计：软复位 → ±8g → normal 模式 ---- */
    ok &= acc_write(ACC_SOFTRESET, RESET_CMD);
    imu_delay_ms(50u);
    ok &= acc_write(ACC_PMU_RANGE, ACC_RANGE_8G);
    imu_delay_ms(5u);
    ok &= acc_write(ACC_PMU_LPW, 0x00u);
    imu_delay_ms(5u);

    /* 校验：SPI 成功 + CHIP_ID 正确(0x0F) + 量程寄存器在合法编码 0..4 内 */
    if (!ok || chip_id != GYR_CHIP_ID_VAL || (range & 0x07u) > 4u) {
        imu_fault = 1u;
        return false;
    }

    imu_fault = 0u;
    return true;
}

/* ---------------- 陀螺仪读数（无 dummy，数据从 rx[1] 开始）---------------- */
bool IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t tx_buf[7] = { (uint8_t)(GYR_RATE_LSB | 0x80u), 0, 0, 0, 0, 0, 0 };
    uint8_t rx_buf[7] = { 0 };

    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 7, 100);
    HAL_GPIO_WritePin(IMU_CS_GYR_GPIO_Port, IMU_CS_GYR_Pin, GPIO_PIN_SET);

    if (st != HAL_OK) {
        imu_spi_errors++;
        *gx = 0;
        *gy = 0;
        *gz = 0;
        return false;
    }

    *gx = (int16_t)((rx_buf[2] << 8) | rx_buf[1]);
    *gy = (int16_t)((rx_buf[4] << 8) | rx_buf[3]);
    *gz = (int16_t)((rx_buf[6] << 8) | rx_buf[5]);
    return true;
}
//
// Created by Lenovo on 2026/11/18.
//
