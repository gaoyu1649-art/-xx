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
#include "comp_servo.h"
#include "Remote_Control.h" 
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WHITE_DEBOUNCE    4       // 搜索进入防抖
#define SEARCH_OMEGA      2.5f
#define K_Y               0.08f   // 横移速度随拐弯幅度改变
#define SEARCH_MAX_TICKS  400     // 最大搜索时间
#define FIND_CONFIRM      4       // 搜索确认防抖
#define SPEED_SCALE       2.0f    // 全向速度统一放大倍数：vx / vy / omega 一起按同比例缩放。

/* ★ phase1（路口正常行驶）朝 yaw_raw 修正航向的比例控制 */
#define PHASE1_OMEGA       1.0f   // 转向限幅（和路口动作的 omega = ±2.0 一致）
#define PHASE1_YAW_DEAD    15.0f   // 航向死区（度）：误差小于它就直行，防止来回抖

/* ★ phase2（终点）：先原地转 PLACE_TURN_DEG 度，再倒车，再放物块 */
#define PLACE_TURN_DEG       180.0f // 要转的角度
#define PLACE_OMEGA          1.0f   // 原地转向限幅
#define PLACE_YAW_TOL        5.0f   // 到位容差（度）
#define PLACE_TURN_MAX_TICKS 800    // 转向超时，防陀螺漂移卡死
#define PLACE_BACK_TICKS     60    // 掉头后倒车拍数（100 × 5ms = 0.5 秒）

// 环岛识别：同一个方向累计旋转超过 RB_TURN_DEG 度判定进了环岛
#define RB_TURN_DEG        405.0f  // 同向累计转角阈值
#define RB_FLIP_TICKS      150u    /* 触发后 omega 反转持续拍数：400 × 5ms = 2s */
#define RB_LPF             0.08f   /* 角速度低通系数：滤掉循迹左右摆动，只留弧线的同向分量 */
#define RB_RATE_MIN        0.05f   /* 角速度门限（°/拍 ≈ 10°/s）：低于此当噪声，不参与判定 */
#define RB_REVERSE_SINGLE  0.3f    /* ★ 单次反向超过这个角度就判定不是环岛（度/拍；0.3°/拍 ≈ 60°/s）*/
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint8_t  roundabout   = 0;      /* 1 = 识别到环岛 */
static   float    rb_yaw_prev  = 0.0f;   /* 上一拍 yaw */
static   float    rb_net       = 0.0f;   /* 同向累计转角（带符号）*/
static   float    rb_rate      = 0.0f;   /* 低通后的角速度（°/拍）*/
static   int8_t   rb_dir       = 0;      /* 锁定的旋转方向：+1/-1，0=未锁定 */
static   uint8_t  rb_lock      = 0;      /* 1 = 已触发；由 Chassis_control 在"强制直行结束"时清零 */
volatile int Arm_ready = 0;                  // 上电初始化只跑一次
volatile int final_check = 0;

/* USER CODE END Variables */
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
void MX_FREERTOS_Init(void);
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  Gray_Init();
  PID_Init(&pid_l1);
  PID_Init(&pid_l2);
  PID_Init(&pid_r1);
  PID_Init(&pid_r2);
  Motor_Init();
  Encoder_Init();
  Motor_Brake();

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
  int motion_cnt               = 100;      // 路口转向动作持续时间（5ms/拍）
  int stop_cnt                 = 1000;
  static uint16_t rb_flip      = 0;        // 环岛反转剩余拍数，0 = 不反转
  static float last_omega      = 0.0f;
  static float search_dir      = 1.0f;
  static uint8_t search_force  = 0;        // 1 = 强制旋转（即使上一拍在直行）
  static uint8_t white_cnt     = 0;
  static uint16_t search_cnt   = 0;
  static uint8_t find_cnt      = 0;
  static uint8_t search_done   = 0;
  static int8_t  search_hint   = 0;        /* 直角交给 search：+1=右 -1=左 */
  static uint8_t wait_cnt      = 0;        /* 直角延迟判定计时 */
  static int8_t  corner_dir    = 0;        /* 直角方向：+1=右 -1=左 */
  static uint8_t hold_cnt      = 100;
  static uint8_t hold_check    = 0;
  volatile uint8_t searching   = 0;
  Model_t prev_model = Gray_Scale;


  for(;;)
  {
    if (imu_ready && model == Gray_Scale && system == Active) {

      // 循迹初始化
      if (prev_model != Gray_Scale) {
        Gray_Init();
        searching = search_done
        = find_cnt = white_cnt
        = search_cnt = 0;
        search_dir   = 1.0f;
        wait_cnt     = 0;
        corner_dir   = 0;
        search_hint  = 0;
        search_force = 0;
        stop_cnt     = 1000;
        motion_cnt = 100;
        yaw_angle = 0.0f;
        rb_yaw_prev = 0.0f;
        yaw_raw = last_omega = 0.0f;
        hold_check = 0;
        hold_cnt   = 100;

        /* ---- 环岛 / 终点残留 ---- */
        roundabout  = 0;             /* 环岛触发标志 */
        rb_flip     = 0;             /* 环岛反转剩余拍数 */
        final_check = 0;             /* 放物块只结算一次 */

        phase  = phase0;
        motion = Straight;
        system = Active;
      }

      State_Judge();

      if (gray_state == Normal || gray_state == Middle) {
        if (search_done) {
          searching   = 0;
          search_force = 0;
          search_done = 0;
          /* ★ 直角窗口（wait_cnt > 0）还没过期时不能清提示：
             0x1C/0x07 之后车常会再压到几拍正常线，
             一旦在这里清掉，真正丢线时就没有转弯方向了 → 冲过直角 */
          if (wait_cnt == 0) search_hint = 0;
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
        if (wait_cnt == 0) search_hint = 0;    /* ★ 同上：直角窗口内保留提示 */
        find_cnt  = 0;
      }

      if (gray_state == Normal) {
        white_cnt = 0;
        omega = Gray_Omega();

          /*  这些图样统一保持上一拍转向，不采用本帧的加权结果
           没有任何方向信息
             10001 (0x11)
             01010 (0x0A)
             11011 (0x1B)
             01110 (0x0E)
             10101 (0x15)
           有方向但加权平均不可靠
             10010 (0x12)  10110 (0x16)  10111 (0x17)
             01001 (0x09)  01101 (0x0D)  11101 (0x1D)
           隔一个压线（有支路汇入）*/
        if (Gray == 0x11 || Gray == 0x0A || Gray == 0x1B
          ||Gray == 0x0E || Gray == 0x15 ||Gray == 0x12
          || Gray == 0x16 || Gray == 0x17 ||Gray == 0x09
          || Gray == 0x0D || Gray == 0x1D || Gray == 0x14
          || Gray == 0x05) {
          omega = last_omega;
          if (Gray == 0x14 || Gray == 0x05) {
            hold_check = 1;
          }
        }
        vx = 0.1f;
        vy = omega * K_Y;

        if (hold_check) {
          hold_cnt--;
          if (Gray == 0x0C || Gray == 0x06) {
            omega = last_omega;
          }
          if (hold_cnt <= 0) {
            hold_check = 0;
            hold_cnt = 100;
          }
        }


        if (Gray != 0x00) {
          last_omega = omega;
        }

      } else if (gray_state == Middle) {
        Gray_BiasReset();            // 中线清空积分
        white_cnt = 0;
        vx = 0.1f;
        omega = 0.0f;
        vy = 0.0f;
        last_omega = 0.0f;
      } else if (gray_state == All_White) {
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
              /* 直角判定指定方向，强制旋转 */
              search_dir   = (float)search_hint;
              search_hint  = 0;
              search_force = 1;
            } else {
              search_dir  = (last_omega >  2.0f) ?  1.0f :
                            (last_omega < -2.0f) ? -1.0f : 1.0f;
            }
            yaw_at_lost = yaw_angle;
          }
          if (!search_force && fabsf(last_omega) <= 2.0f) {
            omega = 0.0f;
            vx    = 0.1f;
            vy    = 0.0f;
          } else {
            omega   = (search_dir > 0) ? SEARCH_OMEGA : -SEARCH_OMEGA;
            vx      = 0.1f;
            vy      = omega * K_Y;
          }
          search_cnt++;
        } else {
          search_done  = 1;
          search_force = 0;
          Motor_Brake();
        }
      } else if (gray_state == All_Black) {
        stop_cnt = 1000;
        // 五路全黑，不同阶段执行不同动作
        if (phase == phase0) {                        //停车识别路线
          motion    = Stop;
          yaw_raw   = yaw_angle;
          white_cnt = 0;
          Motor_Brake();
          HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t*)vision_message, sizeof(vision_message));
        }else if (phase == phase1) {                  // 路口正常行驶：朝 yaw_raw 修正航向
          float dd = yaw_raw - yaw_angle;
          if (dd >  180.0f) dd -= 360.0f;
          if (dd < -180.0f) dd += 360.0f;
          vx = 0.1f;                                  // 边走边修正
          vy = 0.0f;

          if (dd > PHASE1_YAW_DEAD || dd < -PHASE1_YAW_DEAD) {
            omega = (dd > 0.0f) ? -PHASE1_OMEGA : PHASE1_OMEGA;
          } else {
            omega = 0.0f;
            vx = 0.1f;
            vy = 0.0f;
          }
        }else if (phase == phase2) {                 // 终点：转 180° → 倒车 → 放物块
          white_cnt   = 0;
          search_hint = 0;                           /* 终点不做搜索 */
          system = Inactive;

          /* Turn_around / Backward 期间不要重新定目标，
             否则每一拍都会把 yaw_raw 拉到"当前位置 + 180°"，永远转不到位 */
          if (motion != Turn_around && motion != Backward) {
            yaw_raw    = yaw_angle + PLACE_TURN_DEG;
            motion     = Turn_around;
            motion_cnt = PLACE_TURN_MAX_TICKS;       /* ★ 转向超时 4 秒（必须设，否则只转 0.5 秒）*/
          }
        }
      }

        //直角判定：11100(0x1C)=右  00111(0x07)=左，继续前进
        if (Gray == 0x1C || Gray == 0x07) {
          corner_dir = (Gray == 0x1C) ? 1 : -1;
          vx = 0.1f;
          omega = 0.0f;
          vy = 0.0f;
          if (wait_cnt == 0) wait_cnt = 100;         /* 100 拍 = 0.5 秒窗口 */
        }

        if (wait_cnt) {
          wait_cnt --;
          if (Gray == 0x00) {
            /* ★ 延迟判定：窗口内看到全白才确认这是直角，记下方向 */
            search_hint = (corner_dir > 0) ? 1 : -1;
          }
          if (wait_cnt <= 0) {
            wait_cnt  = 0;
            corner_dir = 0;
          }
        }
    }

    // 路口动作
    if (motion != None) {
      if (motion_cnt > 0) motion_cnt--;
      system = Inactive;
      if (motion == Left) {
        omega = -2.0f;
        vx = 0.1f;
        vy = 0.0f;
      }else if (motion == Straight) {
        omega = 0.0f;
        vx = 0.1f;
        vy = 0.0f;
      }else if (motion == Right) {
        omega = 2.0f;
        vx = 0.1f;
        vy = 0.0f;
      }else if (motion == Stop) {
        if (stop_cnt > 0) stop_cnt--;
        Motor_Brake();
        if (stop_cnt <= 0) {                       //超时未收到指令直接走
          motion = None;
          phase = phase1;
          system = Active;
          omega = 0.0f;
          vx = 0.1f;
          vy = 0.0f;
        }
      }else if (motion == Turn_around) {

        float dd = yaw_raw - yaw_angle;
        if (dd >  180.0f) dd -= 360.0f;
        if (dd < -180.0f) dd += 360.0f;

        /* 到位 或 超时（陀螺漂移/堵转）→ 都进倒车，不能只等到位 */
        if (fabsf(dd) <= PLACE_YAW_TOL || motion_cnt <= 0) {
          motion     = Backward;
          motion_cnt = PLACE_BACK_TICKS;         /* ★ 固定倒车时长 */
        } else {
          omega = (dd > 0.0f) ? -PLACE_OMEGA : PLACE_OMEGA;
          vx    = 0.0f;
          vy    = 0.0f;
        }
      }else if (motion == Backward) {
        omega = 0.0f;
        vx    = -0.05f;
        vy    = 0.0f;
      }
    }

    if (final_check) {
      final_check = 0;
      Motor_Brake();
      arm_place_request = true;                /* 龙门抬起 + 夹爪松开 */
      motion = None;
      system = Inactive;
    }

    if (motion_cnt <= 0) {
      motion_cnt = 100;
      if (motion == Backward) {
        /* 倒车结束 → 结算放物块；保持失能，否则门一开 phase2 会重新触发掉头 */
        final_check = 1;
        Motor_Brake();
        motion = None;
        system = Inactive;
      } else if (motion != Stop) {
        motion = None;
        system = Active;
      }
    }
    if (stop_cnt <= 0) {
      motion = None;
      system = Active;
      stop_cnt = 1000;
    }

    // 环岛动作
    if (roundabout) {
      roundabout = 0;                     /* 取走标记，同一个环岛只处理一次 */
      rb_flip    = RB_FLIP_TICKS;         /* 启动 N 拍强制直行 */
    }
    if (rb_flip) {
      rb_flip--;
      if (rb_flip == 0u) {
        /* ★ 强制直行结束 → 解锁，立刻可以继续做环岛判定 */
        rb_lock = 0u;
        rb_net  = 0.0f;
        rb_rate = 0.0f;
        rb_dir  = 0;
      }
      if (gray_state == Normal || gray_state == Middle) {
        omega = 0;
        vx    = 0.1f;
        vy    = 0;
        phase = phase2;
      }
    }

    if (model != Chassis_Control) {
      float rpm[4];
      Chassis_decode(vx * SPEED_SCALE, vy * SPEED_SCALE, omega * SPEED_SCALE, rpm);

      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4; i++) target_rpm[i] = rpm[i];
      taskEXIT_CRITICAL();
    }
    prev_model = model;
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
  /* USER CODE BEGIN Receive_data */
  Remote_Control_Start();
  for (;;) {

    if (imu_ready && Arm_ready) {
      RC_Judge();                     // 收帧 → 解包 → 控底盘/机械臂

      if (huart4.RxState == HAL_UART_STATE_READY) {                // DMA停了就重启
        HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)vision_message, RX_BUF_SIZE);
      }

      if (RC_rx_err) {
        RC_rx_err = 0u;
        USART_RC_FrameReset();                       /* 丢掉半帧，从头组帧 */
        (void)HAL_UART_AbortReceive(&huart5);        /* 把 RxState 强制拉回 READY */
      }
      if (huart5.RxState == HAL_UART_STATE_READY) {  /* 接收没挂上就补挂 */
        (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
      }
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
         全黑(0x1F) = 路口/黑块，也不算环岛弧。 */
      uint8_t on_line = (Gray != 0x00 && Gray != 0x1F);

      if (rb_lock == 0u) {
        if (on_line) {
          rb_rate += (d - rb_rate) * RB_LPF;     /* 低通：滤掉循迹左右摆动 */

          /* ★ 门限：太小的转动是噪声，不参与判定 */
          if (fabsf(rb_rate) >= RB_RATE_MIN) {
            int8_t sgn = (rb_rate > 0.0f) ? 1 : -1;

            if (rb_dir == 0) rb_dir = sgn;      /* 首次有效转动 → 锁定方向 */

            if (sgn == rb_dir) {
              rb_net += fabsf(rb_rate);         /* 同向：累加 */
            } else if (fabsf(d) > RB_REVERSE_SINGLE) {
              /* ★ 单次反向超过 RB_REVERSE_SINGLE 度（用本拍原始转角 d，
                 不是低通后的 rb_rate）→ 认定不是环岛，立刻重新武装。
                 S 弯、被撞、陀螺跳变都会走到这里。 */
              rb_net = 0.0f;
              rb_dir = 0;
            }
          }
        }

        /* ★ 触发后置 rb_lock = 1，锁住不再触发。
           解锁交给 Chassis_control：强制直行（rb_flip）结束就清零，
           不用"等车不转了"那套判据。 */
        if (rb_net >= RB_TURN_DEG) {
          roundabout = 1u;
          rb_net   = 0.0f;
          rb_dir   = 0;
          rb_lock  = 1u;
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
    if (model == Arm_Control && imu_ready) {          // 控制机械臂期间不调用PID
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
  static uint32_t last_refresh_ms = 0; /* 上次读回真实位置的时刻 */

  for (;;) {

    if (!Arm_ready) {                      // 等舵机自己的"上电自启动"结束
      /* ⚠️ 舵机内部有启动位置（协议 #000PCSD!，默认 1500）：
             上电后它【自己】会转到 1500，不需要 MCU 发指令。
             如果这期间我们在发运动帧，两边会互相打断 →
             表现为"龙门和夹爪一起动、一卡一卡、夹爪到不了目标"。
             实测 350ms 远远不够，必须等它走完。 */
      osDelay(2500);
      Arm_Init();
      Arm_ready = 1;
      continue;
    }

    /* ---- ① 切到循迹：强制收起龙门 ---- */
    if (arm_force_fold_request) {
      arm_force_fold_request = 0;
      servo_busy = true;                       /* 阻塞动作开始：摇杆增量暂停 */
      Arm_Gantry_Switch(gantry_down_position);
      servo_busy = false;
      gantry_folded = true;
    }

    /* ---- ② 龙门 收起 ⇄ 放开（bit4）---- */
    if (arm_toggle_gantry_request) {
      arm_toggle_gantry_request = 0;
      gantry_folded = !gantry_folded;
      servo_busy = true;
      Arm_Gantry_Switch(gantry_folded ? gantry_down_position : gantry_up_position);
      servo_busy = false;
    }

    /* ---- ③ 夹爪 加紧 ⇄ 放松（bit3）---- */
    if (arm_toggle_clamp_request) {
      arm_toggle_clamp_request = 0;
      clamp_closed = !clamp_closed;
      servo_busy = true;
      Arm_Clamp_Switch(clamp_closed ? clamp_close_position : clamp_open_position);
      servo_busy = false;
    }

    /* ---- ④ 终点放物块：龙门抬起 + 夹爪松开 ---- */
    if (arm_place_request) {
      arm_place_request = 0;
      servo_busy = true;
      Arm_Gantry_Switch(gantry_up_position);
      Arm_Clamp_Switch (clamp_open_position);
      servo_busy = false;
      gantry_folded = false;
      clamp_closed  = false;
    }

    /* ---- ⑤ 空闲时读回真实位置 + 把 P 夹进机械极限 ----
       摇杆是增量累加，久了一定会漂；定期用真实位置重设软件目标。
       每 500ms 一次，只在"手已松开 + 没有阻塞动作"时才真的读总线。 */
    if ((uint32_t)(HAL_GetTick() - last_refresh_ms) >= 500u) {
      last_refresh_ms = HAL_GetTick();
      Arm_RefreshPosition();
    }

    osDelay(15);
  }
  /* USER CODE END Servo_Control */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
