/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "tim.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <sys/stat.h>
#include "comp_chassis.h"
#include "comp_grayscale.h"
#include "comp_imu.h"
#include "car_radio.h"
#include "car_servo.h"
#include "comp_PID.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_imu.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SEARCH_OMEGA_MIN  1.2f    /* 刚确认丢线时的转向量 */
#define SEARCH_OMEGA_K    0.2f   /* 每拍增量：1.0 → 2.5 需要 10 拍（50ms）*/
#define WHITE_DEBOUNCE    4       /* 连续四拍全白再找线 */
#define SEARCH_OMEGA_MAX  2.5f
#define K_Y               0.08f   /* 横移速度随拐弯幅度改变 */

#define SEARCH_MAX_TICKS  400     /* 400 拍 × 5ms = 2s 最大搜索时间 */
#define FIND_CONFIRM      4       /* 搜索中连续看到线才算真找到 */
/* 全向速度统一放大倍数：vx / vy / omega 一起按同比例缩放。
   注意：omega 放大后 `k = 0.222 × omega` 也会翻倍 */
#define SPEED_SCALE       1.0f

/* 环岛岔路序列判定 */
#define HIST_N            16      /* 历史里保留最近 16 次"稳定状态" */
#define FORK_COOL         400     /* 触发后的冷却拍数：400 拍 = 2s（环岛一圈更长，靠后续循迹走完）*/
#define GRAY_HOLD         2       /* 连续 2 拍读到同一个图样才算稳定、才录入历史 */
#define TURN_MIN_TICKS    20      /* 转向至少持续 20 拍（100ms），防止刚进 Middle 就退出 */
#define TURN_MAX_TICKS    600     /* 兜底：600 拍 = 3s，中线一直看不到就强制退出 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Servo */
osThreadId_t ServoHandle;
const osThreadAttr_t Servo_attributes = {
  .name = "Servo",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Gray_State */
osThreadId_t Gray_StateHandle;
const osThreadAttr_t Gray_State_attributes = {
  .name = "Gray_State",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityRealtime6,
};
/* Definitions for USART_RX */
osThreadId_t USART_RXHandle;
const osThreadAttr_t USART_RX_attributes = {
  .name = "USART_RX",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh7,
};
/* Definitions for IMU */
osThreadId_t IMUHandle;
const osThreadAttr_t IMU_attributes = {
  .name = "IMU",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for PID */
osThreadId_t PIDHandle;
const osThreadAttr_t PID_attributes = {
  .name = "PID",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime7,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Servo_Control(void *argument);
void GrayState_Detect(void *argument);
void Receive_data(void *argument);
void IMU_read(void *argument);
void PID_control(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  Motor_Init();
  Encoder_Init();
  Gray_Init();
  PID_Init(&pid_l1);
  PID_Init(&pid_l2);
  PID_Init(&pid_r1);
  PID_Init(&pid_r2);
  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start(&htim3);
  HAL_TIM_Base_Start(&htim5);
  HAL_TIM_Base_Start(&htim8);
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Servo */
  ServoHandle = osThreadNew(Servo_Control, NULL, &Servo_attributes);

  /* creation of Gray_State */
  Gray_StateHandle = osThreadNew(GrayState_Detect, NULL, &Gray_State_attributes);

  /* creation of USART_RX */
  USART_RXHandle = osThreadNew(Receive_data, NULL, &USART_RX_attributes);

  /* creation of IMU */
  IMUHandle = osThreadNew(IMU_read, NULL, &IMU_attributes);

  /* creation of PID */
  PIDHandle = osThreadNew(PID_control, NULL, &PID_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Servo_Control */
/**
  * @brief  Function implementing the Servo thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Servo_Control */
void Servo_Control(void *argument)
{
  /* USER CODE BEGIN Servo_Control */
  osDelay(300);
  Servo_Probe();
  for (;;) {
    CarControl car = Radio_Read();
    Servo_Update(&car);
    osDelay(50);
  }
  /* USER CODE END Servo_Control */
}

/* USER CODE BEGIN Header_GrayState_Detect */
/**
* @brief Function implementing the Gray_State thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_GrayState_Detect */
static float wrap180(float d)
{
    d = fmodf(d, 360.0f);
    if (d >=  180.0f) d -= 360.0f;
    if (d <  -180.0f) d += 360.0f;
    return -d;
}

void GrayState_Detect(void *argument)
{
  /* USER CODE BEGIN GrayState_Detect */
  volatile uint8_t searching   = 0;
  float vx            = 0.0f;
  float vy            = 0.0f;
  float omega         = 0;
  static float last_omega      = 0.0f;
  static float search_dir      = 1.0f;
  static float yaw_circle_base = 0.0f;
  static float circle_dir      = 0.0f;
  static uint8_t in_black      = 0;
  static uint8_t white_cnt     = 0;
  static uint8_t circle_on     = 0;
  static uint16_t search_cnt   = 0;
  static uint16_t circle_cnt   = 0;
  static uint8_t  find_cnt     = 0;
  static uint8_t  search_done  = 0;
  static uint8_t  turn_on      = 0;
  static float    turn_dir     = 1.0f;      /* 环岛转向方向：-1=左 +1=右 */
  static uint16_t turn_cnt     = 0;          /* 环岛转向剩余计时 */
  static uint8_t  junction_hold = 0;         /* 1 = 路口（外→内），保持输出不动 */
  static uint8_t  wait_kind      = 0;         /* 0=无 1=等全黑之后 2=等直角之后 */
  static int8_t   corner_dir     = 0;         /* 直角方向：+1=右(0x1C) -1=左(0x07) */
  static uint8_t  hist[HIST_N];             /* 灰度历史，hist[0] 最新 */
  static uint8_t  hist_cnt     = 0;
  static uint16_t fork_cool    = 0;         /* 触发后的冷却拍数 */
  static uint8_t  gray_same    = 0;         /* 连续读到同一个值的拍数 */
  static uint8_t  gray_logged  = 0;         /* 当前这个稳定值是否已录入历史 */
  CarMode prev_mode = CAR_AUTO;

  for(;;)
  {
    CarControl car = Radio_Read();
    if (car.mode == CAR_AUTO && prev_mode != CAR_AUTO) {
      Gray_Init();
      IMU_Init();
      searching = search_done = find_cnt = white_cnt = 0;
      search_cnt = circle_cnt = 0;
      in_black = turn_on = circle_on = 0;
      wait_kind  = 0;
      corner_dir = 0;
      yaw_raw = 0.0f;
      last_omega = 0.0f;
      phase = phase0;
    }
    prev_mode = car.mode;

    if (state == Stop || !imu_ready) {
      vx = vy = omega = 0.0f;
    } else if (car.mode != CAR_AUTO) {
      Control_Speed(&car, &vx, &vy, &omega);
    } else {
      State_Judge();
      Motion_Judge();

      /* ==================== 环岛岔路：序列判定 ====================
         hist[0] = 最新样本，往后越旧，每拍向下顺移。

         左环岛（右外圈先亮 → 过渡到右内圈）：
             01100 (0x0C)  ← 最新：右内
             11100 (0x1C)      右外 + 右内
             10100 (0x14)      右外
             00100 (0x04)  ← 最旧
         右环岛 = 镜像（bit0 最左 → bit1 左内）。

         判据（只要"外圈 → 内圈"的顺序，其余一概不管）：
           1) 更早的样本里出现过【最外】那一路（bit4 右 / bit0 左）
           2) 最新那一拍落在【内圈】（bit3 右 / bit1 左），且最外那一路已经退出
           满足 → 朝【相反方向】转：
             bit4(最右) → bit3(右内)  ⇒ 左转
             bit0(最左) → bit1(左内)  ⇒ 右转

         ⚠️ 不再要求：中间传感器亮、对侧安静、出现过 0x04。
            也就是说对侧怎么亮都不影响判断。
         ============================================================ */

      /* ---- 灰度防抖后才录入历史 ----
         连续 GRAY_HOLD 拍读到同一个值才算"稳定"，录入一次；
         这个稳定值在变化之前不会重复录入。
         好处：
           · 单拍闪烁（比如 bit4 只亮一拍）永远不会变成稳定值 → 不进历史
           · hist 里存的是一串"状态变化"，噪声被完全滤掉
           · HIST_N 变成"最近 N 次状态变化"，比固定时间窗更好用 */

      uint8_t logged_now = 0;

      if (gray_same >= GRAY_HOLD && !gray_logged) {
        for (uint8_t i = HIST_N - 1; i > 0; i--) hist[i] = hist[i - 1];
        hist[0] = Gray;
        if (hist_cnt < HIST_N) hist_cnt++;
        gray_logged = 1;                  /* 同一个稳定值只录一次 */
        logged_now  = 1;                  /* 这一拍有新状态 → 需要重新比对模板 */
      }

      if (fork_cool) fork_cool--;

      /* ---- 最外路先亮（0x14=右外、0x05=左外）：忽略，保持上一拍输出 ----
         11-30 那套模板匹配已删除，只保留这一条判定。 */
      if (Gray == 0x14 || Gray == 0x05) {
        junction_hold = 1;
      }
      /* 回到中线 → 解除忽略 */
      if (hist[0] == 0x04 || hist[0] == 0x15) {
        junction_hold = 0;
      }

      if (state == Normal || state == Middle) {
        if (search_done) {
          searching   = 0;
          search_done = 0;
          find_cnt    = 0;
        } else if (find_cnt < FIND_CONFIRM) {
          find_cnt++;
        }
      } else {
        find_cnt = 0;
      }
      if (!search_done && find_cnt >= FIND_CONFIRM) {
        searching = 0;
        find_cnt  = 0;
      }

      /* 黑块：只在 phase0 里刹车 + 记录朝向 yaw_raw（phase1 逻辑已取消）*/
      if (state == All_Black) {
        in_black = 1;
      } else if (in_black) {
        in_black = 0;
      }

      if (state == Normal) {
        white_cnt = 0;
        omega = Gray_Omega();       /* 忽略的情况由下面 junction_hold 统一覆盖 */
        vx = 0.1f;
        vy = omega * K_Y;
        if (Gray != 0x00) {
          last_omega = omega;
        }
      } else if (state == Middle) {
        white_cnt = 0;
        vx = 0.1f;
        omega = 0.0f;
        vy = 0.0f;
        last_omega = 0.0f;
      } else if (state == All_White) {
        if (white_cnt < WHITE_DEBOUNCE) {
          white_cnt++;
          omega = last_omega;
          vx    = 0.1f;
          vy    = 0.0f;
        } else if (!searching ||
                   (fabsf(yaw_angle - yaw_at_lost) <= 360.0f && search_cnt < SEARCH_MAX_TICKS)) {
          if (!searching) {
            searching   = 1;
            search_cnt  = 0;
            search_dir  = (last_omega >  0.05f) ?  1.0f :
                          (last_omega < -0.05f) ? -1.0f : 1.0f;
            yaw_at_lost = yaw_angle;
          }
          if (fabsf(last_omega) <= 0.1f) {
            omega = 0.0f;
            vx    = 0.1f;
            vy    = 0.0f;
          } else {
            float w = SEARCH_OMEGA_MIN + (float)search_cnt * SEARCH_OMEGA_K;
            if (w > SEARCH_OMEGA_MAX) w = SEARCH_OMEGA_MAX;
            omega = w * search_dir;
            vx    = 0.0f;
            vy    = 0.0f;
          }
          search_cnt++;
        } else {
          vx    = 0.0f;
          omega = 0.0f;
          vy    = 0.0f;
          search_done = 1;
          PID_reset(&pid_l1); PID_reset(&pid_l2);
          PID_reset(&pid_r1); PID_reset(&pid_r2);
        }
      } else if (state == All_Black) {
        /* 五路全黑：继续前进，并等待下一个稳定状态 */
        vx = 0.1f;
        omega = 0.0f;
        vy = 0.0f;
        if (wait_kind == 0) wait_kind = 1;
      } else {
        white_cnt = 0;
        omega = 0.0f;
        vx = 0.0f;
        vy = 0.0f;
        Motor_Brake();
      }

      /* ---- 直角判定：11100(0x1C)=右  00111(0x07)=左，继续前进 ---- */
      if (Gray == 0x1C || Gray == 0x07) {
        corner_dir = (Gray == 0x1C) ? 1 : -1;
        vx = 0.1f;
        omega = 0.0f;
        vy = 0.0f;
        if (wait_kind == 0) wait_kind = 2;
      }

      /* ---- 接到"下一个稳定状态"：决定停车 / 旋转找中线 ---- */
      if (logged_now && wait_kind != 0) {
        uint8_t ns = hist[0];

        if (wait_kind == 1 && ns != 0x1F) {
          if (ns == 0x04 || ns == 0x15) {
            /* 下一个是中线 → 记录 yaw_raw、停车、跳出循迹 */
            yaw_raw = yaw_angle;
            state   = Stop;
          } else if (ns == 0x00) {
            /* 下一个是全白 → 朝 yaw_raw 方向旋转，直到中线 */
            float dd = yaw_raw - yaw_angle;
            if (dd >  180.0f) dd -= 360.0f;
            if (dd < -180.0f) dd += 360.0f;
            turn_on  = 1;
            turn_dir = (dd > 0.0f) ? -1.0f : 1.0f;   /* yaw 要增大 = 左转 = omega<0 */
            turn_cnt = 0;
            fork_cool = FORK_COOL;
            junction_hold = 0;
          }
          wait_kind = 0;
        } else if (wait_kind == 2 && ns != 0x1C && ns != 0x07) {
          if (ns == 0x00) {
            /* 直角后是全白 → 朝识别出的方向旋转，直到中线 */
            turn_on  = 1;
            turn_dir = (corner_dir > 0) ? 1.0f : -1.0f;
            turn_cnt = 0;
            fork_cool = FORK_COOL;
            junction_hold = 0;
          }
          /* 其他状态 → 清空判定，继续走 */
          wait_kind  = 0;
          corner_dir = 0;
        }
      }

      if (turn_on) {
        turn_cnt++;
        if ((turn_cnt > TURN_MIN_TICKS && state == Middle) || turn_cnt >= TURN_MAX_TICKS) {
          turn_on  = 0;               /* 看到中线 / 超时 → 交回循迹 */
          turn_cnt = 0;
          omega    = 0.0f;
          vx       = 0.1f;
          vy       = 0.0f;
        } else {
          omega = 2.0f * turn_dir;    /* 方向由触发时的序列决定 */
          vx    = 0.0f;
          vy    = 0.0f;
        }
      }

      if (circle_on) {
        omega = 3.0f * circle_dir;
        vx    = 0.1f;
        vy    = omega * K_Y;
        circle_cnt++;
        if (fabsf(yaw_angle - yaw_circle_base) > 50.0f || circle_cnt > 60) {
          circle_on = 0;
        }
      }
    }

    float rpm[4];
    Chassis_decode(vx * SPEED_SCALE, vy * SPEED_SCALE, omega * SPEED_SCALE, rpm);
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4; i++) target_rpm[i] = rpm[i];
    taskEXIT_CRITICAL();

    osDelay(5);
  }
  /* USER CODE END GrayState_Detect */
}

/* USER CODE BEGIN Header_Receive_data */
/**
* @brief Function implementing the USART_RX thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Receive_data */
void Receive_data(void *argument)
{
  /* USER CODE BEGIN Receive_data */
  Radio_Start();
  for (;;) {
    Radio_Poll();
    osDelay(2);
  }
  /* USER CODE END Receive_data */
}

/* USER CODE BEGIN Header_IMU_read */
/**
* @brief Function implementing the IMU thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_IMU_read */
void IMU_read(void *argument)
{
  /* USER CODE BEGIN IMU_read */
  IMU_Init();                 /* 配置陀螺量程和加速度计量程 */
  IMU_Calibrate();
  /* Infinite loop */
  for(;;)
  {
    // if (state == Middle && motion != Right_Circle && motion != Left_Circle && !searching) {
    //   yaw_angle = 0.0f;
    // }
    IMU_Update();  // 更新偏转角度
    osDelay(5);
  }
  /* USER CODE END IMU_read */
}

/* USER CODE BEGIN Header_PID_control */
/**
* @brief Function implementing the PID thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_PID_control */
void PID_control(void *argument)
{
  /* USER CODE BEGIN PID_control */
  /* Infinite loop */
  for(;;)
  {

    if (fabsf(target_rpm[0]) < 0.5f && fabsf(target_rpm[1]) < 0.5f &&
    fabsf(target_rpm[2]) < 0.5f && fabsf(target_rpm[3]) < 0.5f) {
      Motor_reset();
    } else {
        // 1. 获取当前实际速度
        float rpm_l1 = Encoder_GetSpeed(MOTOR_L1);
        float rpm_l2 = Encoder_GetSpeed(MOTOR_L2);
        float rpm_r1 = Encoder_GetSpeed(MOTOR_R1);
        float rpm_r2 = Encoder_GetSpeed(MOTOR_R2);

        // 2. 计算 PID 输出
        float out_l1 = PID_Calc(&pid_l1, target_rpm[0], rpm_l1);
        float out_l2 = PID_Calc(&pid_l2, target_rpm[1], rpm_l2);
        float out_r1 = PID_Calc(&pid_r1, target_rpm[2], rpm_r1);
        float out_r2 = PID_Calc(&pid_r2, target_rpm[3], rpm_r2);

        // 3. 输出给电机
        Motor_SetSpeed(MOTOR_L1, out_l1);
        Motor_SetSpeed(MOTOR_L2, out_l2);
        Motor_SetSpeed(MOTOR_R1, out_r1);
        Motor_SetSpeed(MOTOR_R2, out_r2);
    }
    osDelay(5);
  }
  /* USER CODE END PID_control */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */