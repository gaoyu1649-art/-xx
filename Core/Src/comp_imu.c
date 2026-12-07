#include "comp_imu.h"
#include "bsp_imu.h"
#include "stm32f1xx_hal.h"
#include <math.h>

/* ⚠️ 这三个变量在两个任务之间共享：
     IMU_read 任务写 yaw_angle，GrayState_Detect 任务读它。*/
volatile float yaw_angle = 0.0f;      // 偏航角（度）
volatile float yaw_raw = 0.0f;        // 循迹时最初朝向
volatile float yaw_at_lost = 0.0f;    // 丢失时的角度
volatile float gyro_z_offset = 0.0f;  // 零漂（Z 轴）
float gyro_x_offset = 0.0f;           // 零漂（X 轴）
float gyro_y_offset = 0.0f;           // 零漂（Y 轴）

volatile int16_t imu_gz_raw  = 0;
volatile int16_t imu_gx_raw  = 0;
volatile int16_t imu_gy_raw  = 0;
volatile float   imu_gz_real = 0.0f;
volatile float   imu_lsb_dps = 16.384f;   /* 当前生效的换算系数 LSB/(°/s) */

/* 零偏校准完成的标志。*/
volatile uint8_t imu_ready = 0;

/* bsp_imu.c 里回读到的陀螺量程寄存器（0x0F）*/
extern volatile uint8_t imu_gyr_range_reg;

/* 按实际生效的量程算 LSB/(°/s)。
   ⚠️ 这颗芯片的编码是 **BMI088 那套**（和 BMI055 手册相反）：
     0 = ±2000   1 = ±1000   2 = ±500   3 = ±250   4 = ±125
   32768 / 满量程 °/s 就是系数。
   之前按 BMI055 手册把 4 当成 ±2000，实际是 ±125（262 LSB/dps），
   却按 16.384 换算 → yaw 被放大 16 倍。 */
static float gyro_lsb_per_dps(void)
{
    switch (imu_gyr_range_reg & 0x07u) {
        case 0:  return  16.384f;   /* ±2000 */
        case 1:  return  32.768f;   /* ±1000 */
        case 2:  return  65.536f;   /* ±500  */
        case 3:  return 131.072f;   /* ±250  */
        default: return 262.144f;   /* ±125  */
    }
}

// 上电静止时调用，校准零漂（三个轴都要）
void IMU_Calibrate(void)
{
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    int16_t gx, gy, gz;
    for(int i = 0; i < 200; i++) {
        IMU_ReadGyro(&gx, &gy, &gz);
        sx += (float)gx;
        sy += (float)gy;
        sz += (float)gz;
        HAL_Delay(5);
    }
    gyro_x_offset = sx / 200.0f;
    gyro_y_offset = sy / 200.0f;
    gyro_z_offset = sz / 200.0f;

    imu_ready = 1;      /* 校准完成才允许电机转 */
}

// 必须在 5ms 周期任务中调用（IMU_read 的 osDelay）
void IMU_Update(void)
{
    int16_t gx, gy, gz;
    IMU_ReadGyro(&gx, &gy, &gz);

    imu_gx_raw = gx;
    imu_gy_raw = gy;
    imu_gz_raw = gz;

    /* ---- yaw 轴（陀螺 Z）角速度 ----
       换算系数按"实际读回来的量程"决定，不再写死 16.4。 */
    float scale = gyro_lsb_per_dps();
    imu_lsb_dps = scale;

    float real_gz = ((float)gz - gyro_z_offset) / scale;   /* °/s */

    imu_gz_real = real_gz;

    /* 死区 0.3 dps（交接包实测值）：压掉静止噪声，但慢转也能计进去 */
    if (fabsf(real_gz) > 0.3f) {
        yaw_angle += real_gz * 0.005f;     /* ⚠️ 必须和任务周期一致：5ms */
    }
}//
// Created by Lenovo on 2026/11/18.
//
