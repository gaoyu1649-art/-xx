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
#include <string.h>
#include <sys/stat.h>
#include "comp_chassis.h"
#include "comp_grayscale.h"
#include "comp_imu.h"
#include "comp_PID.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_imu.h"
#include "usart.h"
#include "usart_user.h"
#include "comp_servo.h"           /* 机械臂：参数 + 驱动 API */
#include "Remote_Control.h"   /* 新遥控：替代 car_radio.c / rc_rx.c */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SEARCH_OMEGA_MIN  0.5f    // 刚确认丢线时的转向量
#define SEARCH_OMEGA_K    0.15f   // 每拍增量
#define WHITE_DEBOUNCE    4       // 搜索进入防抖
#define SEARCH_OMEGA_MAX  2.5f
#define K_Y               0.08f   // 横移速度随拐弯幅度改变
#define SEARCH_MAX_TICKS  400     // 最大搜索时间
#define FIND_CONFIRM      4       // 搜索确认防抖
#define SPEED_SCALE       2.0f    // 全向速度统一放大倍数：vx / vy / omega 一起按同比例缩放。

/* ---- 环岛识别 ----
   同一个方向累计旋转超过 RB_TURN_DEG 度 → 判定进了环岛。
   在 Chassis_control 里取走标记并把 system 切成 Done（停车等指令）。
   反向折半的作用：压掉直道上左右微摆攒出来的假转角。 */
#define RB_TURN_DEG       370.0f   /* 同向累计转角阈值（度）*/
#define RB_FLIP_TICKS      250u    /* 触发后 omega 反转持续拍数：400 × 5ms = 2s */
#define RB_LPF             0.08f   /* 角速度低通系数：滤掉循迹左右摆动，只留弧线的同向分量 */
#define RB_STILL_EPS       0.01f   /* 每拍转角小于这个值算"没在转"（约 2°/s）*/
#define RB_STILL_TICKS     60u     /* 连续 60 拍（300ms）没在转 → 已离开弧线，解锁 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint8_t  roundabout   = 0;      /* 1 = 识别到环岛，等 Chassis_control 取走 */
static   float    rb_yaw_prev  = 0.0f;   /* 上一拍 yaw */
static   float    rb_net       = 0.0f;   /* 同向累计转角（带符号）*/
static   float    rb_rate      = 0.0f;   /* 低通后的角速度（°/拍）*/
static   uint8_t  rb_lock      = 0;      /* 1 = 已触发，等离开弧线才解锁（防同一环岛重复触发）*/
static   uint16_t rb_still     = 0;      /* 连续"没在转"的拍数 */

/* USER CODE END Variables */
/* Definitions for Chassis_control（循迹 + 遥控底盘统一任务）*/
osThreadId_t Chassis_controlHandle;
const osThreadAttr_t Chassis_control_attributes = {
  .name = "Chassis",
  .stack_size = 256 * 4,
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
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for PID */
osThreadId_t PIDHandle;
const osThreadAttr_t PID_attributes = {
  .name = "PID",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime7,
};
/* Definitions for Servo（舵机 / 机械臂一次性动作）*/
osThreadId_t ServoHandle;
const osThreadAttr_t Servo_attributes = {
  .name = "Servo",
  .stack_size = 512 * 4,               /* 2 KB：Arm_Init / ServoBus_Query 有 ~200B 局部数组 */
  .priority = (osPriority_t) osPriorityNormal,
};


/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Chassis_control(void *argument);
void Receive_data(void *argument);
void IMU_read(void *argument);
void PID_control(void *argument);
void Servo_Control(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
/* ==================== FreeRTOS 钩子 ==================== */
/**
 * @brief 任务栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2 时被调用）
 * @note  在这里打断点，看 pcTaskName 就知道是哪个任务的栈不够。
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;) { }        /* ← 断点打这一行 */
}

/**
 * @brief 堆分配失败钩子
 */
void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;) { }        /* ← 断点打这一行 */
}
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  Gray_Init();
  PID_Init(&pid_l1);
  PID_Init(&pid_l2);
  PID_Init(&pid_r1);
  PID_Init(&pid_r2);
  Motor_Init();       /* 启动 TIM8 / TIM2 两路 PWM 并置 0 速度 */
  Encoder_Init();     /* 启动 TIM1/TIM3/TIM5/TIM4 四个编码器 */
  Motor_Brake();      /* 上电先刹住 */
  /* ⚠️ 不要在这里调 Arm_Init()：它内部有 DelayMs→osDelay→vTaskDelay，
     调度器没启动时 pxCurrentTCB = NULL → uxListRemove(NULL) → BusFault。
     上电初始化由 Servo_Control 任务里的 Arm_Init() 负责（它前面有 osDelay(350)）。 */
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
  /* 机械臂摇杆任务 */

  /* creation of Chassis_control（循迹 + 遥控底盘）*/
  Chassis_controlHandle = osThreadNew(Chassis_control, NULL, &Chassis_control_attributes);

  /* creation of USART_RX */
  USART_RXHandle = osThreadNew(Receive_data, NULL, &USART_RX_attributes);

  /* creation of IMU */
  IMUHandle = osThreadNew(IMU_read, NULL, &IMU_attributes);

  /* creation of PID */
  PIDHandle = osThreadNew(PID_control, NULL, &PID_attributes);

  /* 舵机 / 机械臂一次性动作任务 */
  ServoHandle = osThreadNew(Servo_Control, NULL, &Servo_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Chassis_control */
/**
* @brief Function implementing the Chassis_control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Chassis_control */


void Chassis_control(void *argument)
{
  /* USER CODE BEGIN Chassis_control */
  float vx            = 0.0f;
  float vy            = 0.0f;
  float omega         = 0;
  int stop_cnt        = 2000;              // 停车限时，防止视觉模块失效
  int motion_cnt      = 200;               // 路口动作强制执行时间
  static uint16_t rb_flip      = 0;        // 环岛反转剩余拍数，0 = 不反转
  static float last_omega      = 0.0f;
  static float search_dir      = 1.0f;
  static int8_t search_hint    = 0;        // 直角交给 search，+1=右 -1=左
  static uint8_t search_force  = 0;        // 1 = 强制旋转（即使上一拍在直行）
  static uint8_t white_cnt     = 0;
  static uint16_t search_cnt   = 0;
  static uint8_t find_cnt      = 0;
  static uint8_t search_done   = 0;
  static uint8_t wait_cnt      = 0;        // 延迟判定
  static int8_t corner_dir     = 0;        // 直角方向：+1=右 -1=左
  volatile uint8_t searching   = 0;
  System_t prev_system = Active;

  for(;;)
  {
    if (imu_ready) {
      if (system == Chassis_Control) {
        Remote_Control_Drive(&vx, &vy, &omega);       // 遥控控制
      } else if (system == Active){

        // 循迹初始化
        if (system == Active && prev_system != Active) {
          Gray_Init();
          IMU_Init();
          searching = search_done
          = find_cnt = white_cnt
          = search_cnt = 0;
          wait_cnt     = 0;
          corner_dir   = 0;
          search_hint  = 0;
          search_force = 0;
          yaw_raw = last_omega = 0.0f;
          phase = phase0;
        }
        prev_system = system;

        State_Judge();

        if (state == Normal || state == Middle) {
          if (search_done) {
            searching   = 0;
            search_force = 0;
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
          search_force = 0;
          find_cnt  = 0;
        }

        if (state == Normal) {
          white_cnt = 0;
          stop_cnt = 1000;
          omega = Gray_Omega();
          /* ---- 这 13 种图样统一保持上一拍转向，不采用本帧的加权结果 ----

           本帧没有任何方向信息（error 恒为 0）：
             10001 (0x11)
             01010 (0x0A)
             11011 (0x1B)
             01110 (0x0E)
             10101 (0x15)
           有方向但加权平均不可靠
             10010 (0x12)  10110 (0x16)  10111 (0x17)
             01001 (0x09)  01101 (0x0D)  11101 (0x1D)
           隔一个压线
             10100 (0x14)  error = +1.5   （原来会右转）
             00101 (0x05)  error = -1.5   （原来会左转） */
          if (Gray == 0x11 || Gray == 0x0A || Gray == 0x1B ||
              Gray == 0x0E || Gray == 0x15 ||
              Gray == 0x12 || Gray == 0x16 || Gray == 0x17 ||
              Gray == 0x09 || Gray == 0x0D || Gray == 0x1D ||
              Gray == 0x14 || Gray == 0x05) {
            omega = last_omega;
          }
          vx = 0.1f;
          vy = omega * K_Y;
          if (Gray != 0x00) {
            last_omega = omega;
          }
        } else if (state == Middle) {
          Gray_BiasReset();            // 中线清空积分
          white_cnt = 0;
          vx = 0.1f;
          omega = 0.0f;
          vy = 0.0f;
          last_omega = 0.0f;
        } else if (state == All_White) {
          // 防抖
          if (white_cnt < WHITE_DEBOUNCE) {
            white_cnt++;
            omega = last_omega;
            vx    = 0.1f;
            vy    = 0.0f;
          } else if (!searching ||
                   (fabsf(yaw_angle - yaw_at_lost) <= 360.0f && search_cnt < SEARCH_MAX_TICKS)) {
            // 丢线保护
            if (!searching) {
              searching   = 1;
              search_cnt  = 0;
              if (search_hint != 0) {
                // 直角判定指定方向，强制旋转
                search_dir   = (float)search_hint;
                search_hint  = 0;
                search_force = 1;
              } else {
                search_dir  = (last_omega >  0.05f) ?  1.0f :
                            (last_omega < -0.05f) ? -1.0f : 1.0f;
                }
              yaw_at_lost = yaw_angle;
            }
            if (!search_force && fabsf(last_omega) <= 0.1f) {
              omega = 0.0f;
              vx    = 0.1f;
              vy    = 0.0f;
            } else {
                float w = SEARCH_OMEGA_MIN + (float)search_cnt * SEARCH_OMEGA_K;
                if (w > SEARCH_OMEGA_MAX) w = SEARCH_OMEGA_MAX;
                omega = w * search_dir;
                vx    = 0.1f;
                vy    = omega * K_Y;
              }
            search_cnt++;
          } else {
            vx    = 0.0f;
            omega = 0.0f;
            vy    = 0.0f;
            search_done  = 1;
            search_force = 0;
            PID_reset(&pid_l1); PID_reset(&pid_l2);
            PID_reset(&pid_r1); PID_reset(&pid_r2);
          }
        } else if (state == All_Black) {

          // 五路全黑，不同阶段执行不同动作
          if (phase == phase0) {                 //停车识别路线
            motion = Stop;
            yaw_raw = yaw_angle;
            white_cnt = 0;
            omega = 0.0f;
            vx = 0.0f;
            vy = 0.0f;
            Motor_Brake();
            if (stop_cnt <= 0) {                 //超时还未收到指令直接走
              motion = none;
              phase = phase1;
              omega = 0.0f;
              vx = 0.1f;
              vy = 0.0f;
            }
          }else if (phase == phase1) {                 //路口正常行驶
            float dd = yaw_raw - yaw_angle;
            if (dd >  180.0f) dd -= 360.0f;
            if (dd < -180.0f) dd += 360.0f;
            // 遇到黑块朝向初始方向
            search_hint = (dd > 0.0f) ? -1 : 1;
          }else if (phase == phase2) {                 // 终点放置物块
            yaw_raw = yaw_angle;
            track_done = true;               /* 立刻结束循迹，车停住 */
            arm_place_request = true;  /* 请求：龙门抬起 + 夹爪松开（Servo_Control 执行）*/
            white_cnt = 0;
            omega = 0.0f;
            vx    = 0.0f;
            vy    = 0.0f;
            Motor_Brake();
          }
        } else {
          white_cnt = 0;
          omega = 0.0f;
          vx = 0.0f;
          vy = 0.0f;
          Motor_Brake();
        }
        //直角判定：11100(0x1C)=右  00111(0x07)=左，继续前进
        if (Gray == 0x1C || Gray == 0x07) {
          corner_dir = (Gray == 0x1C) ? 1 : -1;
          vx = 0.1f;
          omega = 0.0f;
          vy = 0.0f;
          if (wait_cnt == 0) wait_cnt = 60;
        }

        if (wait_cnt) {
          wait_cnt --;
          if (Gray == 0x00) {
            search_hint = (corner_dir > 0) ? 1 : -1;
          }
          if (wait_cnt <= 0) {
            wait_cnt  = 0;
            corner_dir = 0;
          }
        }
      }
    }
      // 路口动作
      if (motion != none) {
        if (motion == one) {
          if (motion_cnt > 0) {
            omega = -2.0f;
            vx = 0.1f;
            vy = 0.0f;
            motion_cnt--;
          }
        }else if (motion == two) {
          if (motion_cnt > 0) {
            omega = 0.0f;
            vx = 0.1f;
            vy = 0.0f;
            motion_cnt--;
          }
        }else if (motion == three) {
          if (motion_cnt > 0) {
            omega = 2.0f;
            vx = 0.1f;
            vy = 0.0f;
            motion_cnt--;
          }
        }
      }
      if (!motion_cnt) {
        motion_cnt=200;
        motion = none;
      }
      if (motion == Stop) {
        stop_cnt--;   /* 起点等待计时：只有 phase0 才递减，5 秒后自动前进 */
      }

      if (roundabout) {
        roundabout = 0;                     /* 取走标记，同一个环岛只处理一次 */
        rb_flip    = RB_FLIP_TICKS;         /* 启动 N 秒反转 */
      }
      if (rb_flip) {
        rb_flip--;
        if (state == Normal || state == Middle) {
          omega = 0;
          vx    = 0.1f;
          vy    = 0;
        }
      }

    float rpm[4];
    Chassis_decode(vx * SPEED_SCALE, vy * SPEED_SCALE, omega * SPEED_SCALE, rpm);

    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4; i++) target_rpm[i] = rpm[i];
    taskEXIT_CRITICAL();

    osDelay(5);
  }
  /* USER CODE END Chassis_control */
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
  HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t*)receive_message, sizeof(receive_message));
  /* USER CODE BEGIN Receive_data */
  Remote_Control_Start();
  for (;;) {
    Remote_Control_Poll();

    if (huart4.RxState == HAL_UART_STATE_READY) {                // DMA停了就重启
      HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)receive_message, RX_BUF_SIZE);
    }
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
  IMU_Init();               // 配置陀螺量程和加速度计量程
  IMU_Calibrate();
  /* Infinite loop */
  for(;;)
  {
    IMU_Update();           // 更新偏转角度

    /* ==================== 环岛识别 ====================
       同一个方向累计旋转超过 RB_TURN_DEG 度 → 判定进了环岛。*/
    {
      float d = yaw_angle - rb_yaw_prev;     /* 本拍转角（度）*/
      rb_yaw_prev = yaw_angle;

      /* ★ 只有"看得到线"的时候才累计：
         全白(0x00) = 正在 search 兜圈找线，那时的旋转不是车身走出来的；
         全黑(0x1F) = 路口/黑块，也不算环岛弧。
         不加这道门，search 转 2.4 秒就能攒出 350° 触发假环岛。 */
      uint8_t on_line = (Gray != 0x00 && Gray != 0x1F);

      if (rb_lock == 0u) {
        if (on_line) {
          /* ---- 武装中且在线：低通后累计 ---- */
          /* ★ 低通滤掉循迹左右摆动，只留弧线的同向分量。
             之前用"反向折半"，一正一负的抖动每次都把累计值打半折，永远涨不上去。 */
          rb_rate += (d - rb_rate) * RB_LPF;
          rb_net  += rb_rate;
        }

        if (fabsf(rb_net) >= RB_TURN_DEG) {
          roundabout  = 1u;
          rb_net   = 0.0f;
          rb_lock  = 1u;          /* ★ 锁住：同一个环岛不会再触发 */
          rb_still = 0;
        }
      } else {
        /* ---- 已触发：等车真的不转了（离开弧线）才解锁 ---- */
        if (fabsf(d) < RB_STILL_EPS) {
          if (rb_still < RB_STILL_TICKS) rb_still++;
        } else {
          rb_still = 0;
        }

        if (rb_still >= RB_STILL_TICKS) {
          rb_lock     = 0u;          /* 重新武装，可以检测下一个环岛 */
          rb_still    = 0;
          rb_net      = 0.0f;
          rb_rate     = 0.0f;
        }
      }
    }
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
    if (system == Arm_Control) {
      Motor_Brake();
      osDelay(5);
    } else {
      float rpm_l1 = Encoder_GetSpeed(MOTOR_L1);
      float rpm_l2 = Encoder_GetSpeed(MOTOR_L2);
      float rpm_r1 = Encoder_GetSpeed(MOTOR_R1);
      float rpm_r2 = Encoder_GetSpeed(MOTOR_R2);

      if (fabsf(target_rpm[0]) < 0.5f && fabsf(target_rpm[1]) < 0.5f &&
      fabsf(target_rpm[2]) < 0.5f && fabsf(target_rpm[3]) < 0.5f) {
        Motor_Brake();
      } else {
        // 计算 PID 输出
        float out_l1 = PID_Calc(&pid_l1, target_rpm[0], rpm_l1);
        float out_l2 = PID_Calc(&pid_l2, target_rpm[1], rpm_l2);
        float out_r1 = PID_Calc(&pid_r1, target_rpm[2], rpm_r1);
        float out_r2 = PID_Calc(&pid_r2, target_rpm[3], rpm_r2);

        // 输出给电机
        Motor_SetSpeed(MOTOR_L1, out_l1);
        Motor_SetSpeed(MOTOR_L2, out_l2);
        Motor_SetSpeed(MOTOR_R1, out_r1);
        Motor_SetSpeed(MOTOR_R2, out_r2);
      }
    }



    osDelay(5);
  }
  /* USER CODE END PID_control */
}

void Servo_Control(void *argument)
{
  /* USER CODE BEGIN Servo_Control */
  static bool gantry_folded = false;   /* false = 放开(1500)，true = 收起(2450) */
  static bool clamp_closed  = false;   /* false = 放松(1000)，true = 加紧(2200) */
  bool boot_done = false;                  /* 上电初始化只跑一次 */

  for (;;) {
    /* ---- ⓪ 上电初始化（只跑一次，约 2.5 秒）----
       设三个舵机的模式 + 下发初始位置 + 读回校准 axis_cmd[]。
       ⚠️ 必须等调度器起来之后再做，所以放在这里而不是 MX_FREERTOS_Init。 */
    if (!boot_done) {
      osDelay(350);                    /* 等舵机上电稳定 */
      Arm_Init();
      boot_done = true;
      continue;
    }

    /* ---- ① 切到循迹：强制收起龙门 ---- */
    if (arm_force_fold_request) {
      arm_force_fold_request = 0;
      Arm_Gantry_Switch(gantry_down_position);
      gantry_folded = true;
    }

    /* ---- ② 龙门 收起 ⇄ 放开（bit4）---- */
    if (arm_toggle_gantry_request) {
      arm_toggle_gantry_request = 0;
      gantry_folded = !gantry_folded;
      Arm_Gantry_Switch(gantry_folded ? gantry_down_position : gantry_up_position);
    }

    /* ---- ③ 夹爪 加紧 ⇄ 放松（bit3）---- */
    if (arm_toggle_clamp_request) {
      arm_toggle_clamp_request = 0;
      clamp_closed = !clamp_closed;
      Arm_Clamp_Switch(clamp_closed ? clamp_close_position : clamp_open_position);
    }

    /* ---- ④ 终点放物块：龙门抬起 + 夹爪松开 ---- */
    if (arm_place_request) {
      arm_place_request = 0;
      Arm_Gantry_Switch(gantry_up_position);
      Arm_Clamp_Switch (clamp_release_position);
      gantry_folded = false;
      clamp_closed  = false;
    }

    /* ---- ⑥ 摇杆手动控制 ---- */
    Arm_RefreshStick();                /* 本拍摇杆快照（只读一次）*/
    CarControl c = Radio_Read();
    if (c.mode == CAR_ARM && c.connected) {
      Arm_Gantry();
      Arm_Clamp();
      Arm_Lift();
    }

    osDelay(15);
  }
  /* USER CODE END Servo_Control */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
