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
#include "car_radio.h"
#include "car_servo.h"
#include "comp_PID.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_imu.h"
#include "usart.h"
#include "usart_user.h"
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
#define SPEED_SCALE       1.0f    // 全向速度统一放大倍数：vx / vy / omega 一起按同比例缩放。
#define FORK_COOL         400     // 触发后的冷却拍数

/* ---- 环岛识别 ----
   同一个方向累计旋转超过 RB_TURN_DEG 度 → 判定进了环岛。
   在 GrayState_Detect 里取走标记并把 system 切成 Done（停车等指令）。
   反向折半的作用：压掉直道上左右微摆攒出来的假转角。 */
#define RB_TURN_DEG       400.0f   /* 同向累计转角阈值（度）*/
#define RB_FLIP_TICKS      400u    /* 触发后 omega 反转持续拍数：400 × 5ms = 2s */
#define RB_LPF             0.08f   /* 角速度低通系数：滤掉循迹左右摆动，只留弧线的同向分量 */
#define RB_STILL_EPS       0.01f   /* 每拍转角小于这个值算"没在转"（约 2°/s）*/
#define RB_STILL_TICKS     60u     /* 连续 60 拍（300ms）没在转 → 已离开弧线，解锁 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* ---- 环岛识别状态（IMU_read 写，GrayState_Detect 读）---- */
volatile uint8_t  roundabout   = 0;      /* 1 = 识别到环岛，等 GrayState_Detect 取走 */
volatile uint16_t rb_count     = 0;      /* 累计识别到的环岛个数（调试）*/
volatile float    rb_net_dbg   = 0.0f;   /* 当前同向累计转角（调试）*/
static   float    rb_yaw_prev  = 0.0f;   /* 上一拍 yaw */
static   float    rb_net       = 0.0f;   /* 同向累计转角（带符号）*/
static   float    rb_rate      = 0.0f;   /* 低通后的角速度（°/拍）*/
static   float    rb_yaw0      = 0.0f;   /* 武装点的 yaw，用来算真实转角 */
volatile float    rb_trig_deg  = 0.0f;   /* 触发瞬间的真实转角（度）—— 调试用 */
volatile float    rb_trig_net  = 0.0f;   /* 触发瞬间的 rb_net —— 和上面的差值就是"漏算" */
volatile uint16_t rb_skip_cnt  = 0;      /* 因 on_line=0 被跳过的拍数 */
static   uint8_t  rb_lock      = 0;      /* 1 = 已触发，等离开弧线才解锁（防同一环岛重复触发）*/
static   uint16_t rb_still     = 0;      /* 连续"没在转"的拍数 */
volatile uint8_t  rb_lock_dbg  = 0;      /* 调试：1 = 锁定中 */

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
  HAL_TIM_Base_Start(&htim2);
  HAL_TIM_Base_Start(&htim3);
  HAL_TIM_Base_Start(&htim4);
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


void GrayState_Detect(void *argument)
{
  /* USER CODE BEGIN GrayState_Detect */
  float vx            = 0.0f;
  float vy            = 0.0f;
  float omega         = 0;
  int stop_cnt        = 2000;              // 停车限时，防止视觉模块失效
  int motion_cnt      = 200;               // 路口动作强制执行时间
  static uint16_t rb_flip       = 0;        // 环岛反转剩余拍数，0 = 不反转
  static float last_omega      = 0.0f;
  static float search_dir      = 1.0f;
  static int8_t search_hint    = 0;        // 直角交给 search，+1=右 -1=左
  static uint8_t search_force  = 0;        // 1 = 强制旋转（即使上一拍在直行）
  static uint8_t white_cnt     = 0;
  static uint16_t search_cnt   = 0;
  static uint8_t find_cnt      = 0;
  static uint8_t search_done   = 0;
  static uint8_t wait_cnt          = 0;        // 延迟判定
  static int8_t corner_dir     = 0;        // 直角方向：+1=右 -1=左
  static uint16_t fork_cool    = 0;        // 触发后冷却
  volatile uint8_t searching   = 0;
  CarMode prev_mode = CAR_AUTO;

  for(;;)
  {
    CarControl car = Radio_Read();

    if (car.mode == CAR_AUTO && prev_mode != CAR_AUTO) {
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
      system = Active;
    }
    prev_mode = car.mode;

    if (system == Done || !imu_ready) {
      vx = vy = omega = 0.0f;
    } else if (car.mode != CAR_AUTO) {
      Control_Speed(&car, &vx, &vy, &omega);
    } else {

      State_Judge();

      if (fork_cool) fork_cool--;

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

           【对称组】本帧没有任何方向信息（error 恒为 0）：
             10001 (0x11)
             01010 (0x0A)
             11011 (0x1B)
             01110 (0x0E)
             10101 (0x15)
           【支路组】有方向但加权平均不可靠
             10010 (0x12)  10110 (0x16)  10111 (0x17)
             01001 (0x09)  01101 (0x0D)  11101 (0x1D)
           【最外路组】隔一个压线，旧版 junction_hold 判为"最外侧的路"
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
        if (phase == phase0) {    //停车识别路线
          system = Stop;
          yaw_raw = yaw_angle;
          white_cnt = 0;
          omega = 0.0f;
          vx = 0.0f;
          vy = 0.0f;
          Motor_Brake();
          if (stop_cnt <= 0) {                 //超时还未收到指令直接走
            system = Active;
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
          fork_cool   = FORK_COOL;
          fork_cool = FORK_COOL;
        }else if (phase == phase2) {                 // 终点放置物块
          yaw_raw = yaw_angle;
          system  = Done;
          if (fabsf(yaw_angle - yaw_raw) > 170.0f) {
            white_cnt = 0;
            omega = 0.0f;
            vx = 0.0f;
            vy = 0.0f;
            Motor_Brake();
          }else {
            omega = 2.0f;
            vx    = 0.0f;
            vy    = 0.0f;
          }
          white_cnt = 0;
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
        if (wait_cnt == 0) wait_cnt = 1;
      }

      if (wait_cnt) {
        if (Gray == 0x00) {
          search_hint = (corner_dir > 0) ? 1 : -1;
          fork_cool   = FORK_COOL;
        }
        wait_cnt  = 0;
        corner_dir = 0;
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
    if (system == Stop) {
      stop_cnt--;
    }
    /* ==================== 环岛：触发后 omega 反转 N 秒 ====================
       IMU_read 里同向转满 RB_TURN_DEG(350°) 后置 roundabout = 1，
       这里取走标记并启动反转计时：接下来 RB_FLIP_TICKS 拍把 omega 取负，
       计时走完自动恢复（标记在取走时就清了）。

       ⚠️ 只在正常循迹（Normal / Middle）时翻转。
          search 期间（全白找线）不能翻，否则会朝反方向兜圈越转越偏。 */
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
  HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t*)receive_message, sizeof(receive_message));
  /* USER CODE BEGIN Receive_data */
  Radio_Start();
  for (;;) {
    Radio_Poll();

    if (huart4.RxState == HAL_UART_STATE_READY) {                // UART4 接收守护：DMA 停了就重启，避免一次错误后永久收不到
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
  rb_yaw0 = yaw_angle;      /* 记武装点 yaw */
  /* Infinite loop */
  for(;;)
  {
    IMU_Update();           // 更新偏转角度

    /* ==================== 环岛识别 ====================
       同一个方向累计旋转超过 RB_TURN_DEG 度 → 判定进了环岛。
       yaw_angle 是不折返的累加值（comp_imu.c 没做 ±180 归一），
       所以这里直接算差分就行，不用处理回绕。

       ⚠️ 反向折半：直道上车身左右微摆，每摆 ±5° 也能累积，
          方向一翻就把累计值打半折，微摆攒不出假转角。 */
    {
      float d = yaw_angle - rb_yaw_prev;     /* 本拍转角（度）*/
      rb_yaw_prev = yaw_angle;
      rb_lock_dbg = rb_lock;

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
        } else {
          /* 全白(search) / 全黑(路口) 期间的旋转不算，但要记下跳过了多少拍 */
          if (rb_skip_cnt < 0xFFFFu) rb_skip_cnt++;
        }
        rb_net_dbg = rb_net;

        if (fabsf(rb_net) >= RB_TURN_DEG) {
          roundabout  = 1u;
          rb_trig_deg = yaw_angle - rb_yaw0;   /* 触发瞬间的真实转角 */
          rb_trig_net = rb_net;                /* 触发瞬间的累计值 */
          rb_count++;
          rb_net   = 0.0f;
          rb_lock  = 1u;          /* ★ 锁住：同一个环岛不会再触发 */
          rb_still = 0;
        }
      } else {
        /* ---- 已触发：等车真的不转了（离开弧线）才解锁 ---- */
        rb_net_dbg = 0.0f;
        if (fabsf(d) < RB_STILL_EPS) {
          if (rb_still < RB_STILL_TICKS) rb_still++;
        } else {
          rb_still = 0;
        }

        if (rb_still >= RB_STILL_TICKS) {
          rb_lock     = 0u;          /* 重新武装，可以检测下一个环岛 */
          rb_yaw0     = yaw_angle;   /* 记武装点，用于下次算真实转角 */
          rb_skip_cnt = 0;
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
    if (fabsf(target_rpm[0]) < 0.5f && fabsf(target_rpm[1]) < 0.5f &&
    fabsf(target_rpm[2]) < 0.5f && fabsf(target_rpm[3]) < 0.5f) {
      Motor_Brake();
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