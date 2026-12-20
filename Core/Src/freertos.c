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
#include "bsp_grayscale.h"
#include "comp_grayscale.h"
#include "comp_imu.h"
#include "comp_PID.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_imu.h"
#include "usart.h"
#include "usart_user.h"
#include "bsp_servo.h"
#include "comp_servo.h"
#include "led_show.h"
#include "Remote_Control.h"
#include "comp_mission.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WHITE_DEBOUNCE    4       // 确认丢线防抖
#define SEARCH_OMEGA      2.5f
#define K_Y               0.08f   // 横移速度随拐弯幅度改变
#define SEARCH_MAX_TICKS  400     // 最大搜索时间
#define FIND_CONFIRM      4       // 确认回轨防抖
#define SPEED_SCALE       2.0f    // 全向速度统一放大倍数：vx / vy / omega 一起按同比例缩放。
#define EXIT_STRAIGHT_CORRECTION_SCALE 1.0f  // 出环后直道近中心小误差的横移/转向倍率

/* ★ phase1（路口正常行驶）朝 yaw_raw 修正航向的比例控制 */
#define PHASE1_OMEGA       1.0f   // 转向限幅
#define PHASE1_YAW_DEAD    15.0f   // 误差小于它就直行，防止来回抖

/* ★ phase2（终点）：先原地转 PLACE_TURN_DEG 度，再倒车，再放物块 */
#define PLACE_TURN_DEG       180.0f // 要转的角度
#define PLACE_OMEGA          1.0f   // 原地转向限幅
#define PLACE_YAW_TOL        5.0f   // 到位容差（度）
#define PLACE_TURN_MAX_TICKS 800    // 转向超时，防陀螺漂移卡死
#define PLACE_BACK_TICKS     60     // 掉头后倒车拍数（60 × 5ms = 0.3 秒；如需 0.5 秒改为 100）
#define PLACE_FALLBACK_DEG   120.0f // 掉头超时兜底最小已转角度（低于此视为掉头失败急停不放物）
#define MOTION_ACTION_TICKS  100    // 路口直行/起步直行拍数（100 × 5ms = 0.5 秒）

/* ★ 路口左/右转（视觉数字 1/3）：先往前走一小段让车中心压到横线上，再靠陀螺仪原地精准转 90° */
#define TURN90_FWD_TICKS     110u   /* 转向前的直行拍数：110 × 5ms = 0.55s（约前进 11cm；不够往前加大、走过头减小）*/
#define TURN90_DEG           90.0f  /* 路口目标转角（度）*/
#define TURN90_YAW_TOL       3.0f   /* 到位提前量（度），抵消刹车惯性防过冲 */
#define TURN90_OMEGA         1.2f   /* 原地转 90° 角速度（最后 20° 自动半速收尾）*/
#define TURN90_MAX_TICKS     400    /* 转 90° 超时保护：400 × 5ms = 2.0s */

/* 用连续弯道净转角确认入环，再用相对路口的航向判断出口。 */
#define RB_MIN_ARC_DEG     240.0f  /* 圆环连续弯道最少净转角（兼容 1 道汇合点 +85° 反拐抵扣后 ~307° > 240°）*/
#define RB_EXIT_YAW_DEG    352.0f  /* 相对路口竖直朝向的出环净航向阈值（与此前 2 道完美出弯的 -355° 对齐）*/
#define RB_FLIP_TICKS      150u    /* 触发后强制直行拍数：150 × 5ms = 0.75s */
#define LIGHT_CORNER_TOL_DEG 15.0f /* 出环后直角弯，左右场均按 90° ± 15° 判断 */
#define RB_STRAIGHT_DPS    15.0f   /* 低通角速度低于此值（°/s）视为走直线 */
#define RB_STRAIGHT_TICKS  60u     /* 连续直行 60 拍（0.3s）清零累计转角，防普通弯道误累加 */

/* 遥控底盘航向保持：松开转向摇杆后的惯性稳定窗口（30 × 5ms = 150ms），避免松手回弹 */
#define RC_YAW_SETTLE_TICKS  30u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint8_t  roundabout      = 0;     /* 1 = 识别到环岛（已转满一圈）*/
static   float    rb_yaw_prev     = 0.0f;  /* 上一拍 yaw */
volatile float    rb_yaw_origin   = 0.0f;  /* 路口竖直朝上基准航向（度）*/
volatile float    rb_yaw_delta    = 0.0f;  /* 相对路口基准的当前净航向角（度）*/
volatile float    rb_net          = 0.0f;  /* 连续弯道净转角（无反向清零）*/
static   uint16_t rb_straight_cnt = 0u;    /* 连续直行拍数（达到阈值清零 rb_net）*/
static   float    rb_gz_lpf       = 0.0f;  /* 低通角速度（°/s），滤除直道循迹左右微摆 */
static volatile uint8_t rb_lock   = 0u;    /* 1 = 已触发；由 Chassis_control 在强制直行结束时清零 */
static volatile uint8_t rb_done   = 0u;    /* 1 = 全程唯一环岛已完成，锁死防二次误触发 */
static volatile uint8_t searching   = 0u;  /* 1 = 正在丢线兜圈找线 */
static volatile uint8_t search_done = 0u;  /* 1 = 丢线找线超时已停车 */
volatile int Arm_ready = 0;              // 上电初始化只跑一次
static volatile bool gantry_folded;
volatile int final_check = 0;
volatile float rc_target_yaw = 0.0f;     /* 遥控航向保持的目标角（度）*/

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
static bool arm_ready_for_route(void)
{
  return Arm_ready && !arm_force_fold_request && !servo_busy && gantry_folded &&
         !arm_toggle_gantry_request && !arm_place_request;
}

/* 用净转角抵消来回摆动，丢线搜寻时即使转够角度也不启用灯色。 */
static bool light_corner_complete(float delta, bool on_line, uint8_t *ticks)
{
  if (on_line && fabsf(fabsf(delta) - TURN90_DEG) <= LIGHT_CORNER_TOL_DEG) {
    if (*ticks < FIND_CONFIRM) ++*ticks;
  } else {
    *ticks = 0u;
  }
  return *ticks >= FIND_CONFIRM;
}

/* 纯灰度简单循迹的独立局部状态，不复用/污染 AUTO_RUN 的 phase/环岛/终点变量。 */
typedef struct {
  float last_omega;
  float search_dir;
  uint16_t search_cnt;
  uint8_t searching;
  uint8_t search_done;
  uint8_t white_cnt;
  uint8_t find_cnt;
  uint8_t hold_cnt;
  uint8_t hold_check;
  bool active;
} SimpleFollowState;

static void simple_follow_reset(SimpleFollowState *s)
{
  s->last_omega = 0.0f;
  s->search_dir = 1.0f;
  s->search_cnt = 0u;
  s->searching = 0u;
  s->search_done = 0u;
  s->white_cnt = 0u;
  s->find_cnt = 0u;
  s->hold_cnt = 100u;
  s->hold_check = 0u;
  s->active = true;
  Gray_Init();
  vx = vy = omega = 0.0f;
  motion = None;
  finish_locked = 0u;
  system = Active;
}

static void simple_follow_step(SimpleFollowState *s, bool entering)
{
  if (entering || !s->active) simple_follow_reset(s);

  /* 等 arm_force_fold_request 被舵机任务真正做完；不依赖视觉或 IMU。 */
  if (!arm_ready_for_route()) {
    vx = vy = omega = 0.0f;
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4u; i++) target_rpm[i] = 0.0f;
    taskEXIT_CRITICAL();
    Motor_Brake();
    return;
  }

  State_Judge();
  if (gray_state == Normal || gray_state == Middle || gray_state == All_Black) {
    if (s->search_done) {
      s->searching = 0u;
      s->search_done = 0u;
      s->find_cnt = 0u;
    } else if (s->find_cnt < FIND_CONFIRM) {
      s->find_cnt++;
    }
  } else {
    s->find_cnt = 0u;
  }
  if (!s->search_done && s->find_cnt >= FIND_CONFIRM) {
    s->searching = 0u;
    s->find_cnt = 0u;
  }

  if (gray_state == Normal || gray_state == All_Black) {
    /* 沿用原 Normal 分支的 Gray_Omega、特殊图样保持、短时保向与权重。 */
    s->white_cnt = 0u;
    omega = Gray_Omega();
    if (Gray == 0x11 || Gray == 0x0A || Gray == 0x1B ||
        Gray == 0x0E || Gray == 0x15 || Gray == 0x12 ||
        Gray == 0x16 || Gray == 0x17 || Gray == 0x09 ||
        Gray == 0x0D || Gray == 0x1D || Gray == 0x14 ||
        Gray == 0x05) {
      omega = s->last_omega;
      if (Gray == 0x14 || Gray == 0x05) s->hold_check = 1u;
    }
    if (s->hold_check) {
      if (s->hold_cnt > 0u) s->hold_cnt--;
      if (Gray == 0x0C || Gray == 0x06) omega = s->last_omega;
      if (s->hold_cnt == 0u) {
        s->hold_check = 0u;
        s->hold_cnt = 100u;
      }
    }
    vx = 0.1f;
    vy = omega * K_Y;
    if (Gray != 0x00u) s->last_omega = omega;
  } else if (gray_state == Middle) {
    Gray_BiasReset();
    s->white_cnt = 0u;
    vx = 0.1f;
    omega = 0.0f;
    vy = 0.0f;
    s->last_omega = 0.0f;
  } else { /* All_White：短时保持原转向，之后有限拍搜索，不靠 yaw/IMU */
    if (s->white_cnt < WHITE_DEBOUNCE) {
      s->white_cnt++;
      omega = s->last_omega;
      vx = 0.1f;
      vy = 0.0f;
    } else if (!s->search_done) {
      if (!s->searching) {
        s->searching = 1u;
        s->search_cnt = 0u;
        s->search_dir = (s->last_omega > 2.0f) ? 1.0f
                      : ((s->last_omega < -2.0f) ? -1.0f : 1.0f);
      }
      if (s->search_cnt < SEARCH_MAX_TICKS) {
        if (fabsf(s->last_omega) <= 2.0f) {
          omega = 0.0f;
          vx = 0.1f;
          vy = 0.0f;
        } else {
          omega = (s->search_dir > 0.0f) ? SEARCH_OMEGA : -SEARCH_OMEGA;
          vx = 0.1f;
          vy = omega * K_Y;
        }
        s->search_cnt++;
      } else {
        s->search_done = 1u;
        vx = vy = omega = 0.0f;
      }
    } else {
      vx = vy = omega = 0.0f;
    }
  }

  float rpm[4];
  Chassis_decode(vx * SPEED_SCALE, vy * SPEED_SCALE, omega * SPEED_SCALE, rpm);
  taskENTER_CRITICAL();
  for (unsigned i = 0; i < 4u; i++) target_rpm[i] = rpm[i];
  taskEXIT_CRITICAL();
}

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
  PID_InitParam(&pid_yaw, RC_YAW_KP, RC_YAW_KI, RC_YAW_KD, RC_YAW_OUT_MAX);
  Motor_Init();
  Encoder_Init();
  Motor_Brake();
  Servo_BusInit();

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
#ifndef CARROTCUP_LED_OFF
  /* 灯效只在控制任务空闲时运行，独立静态栈不占用原任务的堆。 */
  static StaticTask_t led_task;
  static StackType_t led_stack[256] __attribute__((aligned(8)));
  const osThreadAttr_t led_attributes = {
    .name = "LED",
    .priority = osPriorityLow,
    .cb_mem = &led_task,
    .cb_size = sizeof led_task,
    .stack_mem = led_stack,
    .stack_size = sizeof led_stack,
  };
  (void)osThreadNew(LedShow_Task, NULL, &led_attributes);
#endif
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
  int motion_cnt               = MOTION_ACTION_TICKS; // 路口转向动作持续时间（5ms/拍）
  static uint16_t rb_flip      = 0;        // 出环强制直行剩余拍数
  float corner_origin = 0.0f;
  uint8_t corner_line_ticks = 0u;
  static float last_omega      = 0.0f;
  static float search_dir      = 1.0f;
  static uint8_t search_force  = 0;        // 1 = 强制旋转（即使上一拍在直行）
  static uint8_t white_cnt     = 0;
  static uint16_t search_cnt   = 0;
  static uint8_t find_cnt      = 0;
  static int8_t  search_hint   = 0;        /* 直角交给 search：+1=右 -1=左 */
  static uint8_t wait_cnt      = 0;        /* 直角延迟判定计时 */
  static int8_t  corner_dir    = 0;        /* 直角方向：+1=右 -1=左 */
  static uint8_t hold_cnt      = 100;
  static uint8_t hold_check    = 0;
  static uint8_t rc_yaw_locked = 0;        /* 1 = 遥控平移/直行期间已锁定目标航向 */
  static uint8_t rc_yaw_settle = 0;        /* 松开转向杆后的惯性稳定倒计时（5ms/拍）*/
  uint8_t  start_pad_clear_cnt = 0u;       /* 起步离开蓝/红启动垫压上正常单线的确认计数 */
  uint16_t turn_fwd_cnt        = 0u;       /* 路口左/右转前的直行倒计时（5ms/拍）*/
  float    turn_start_yaw      = 0.0f;     /* 路口开始左/右转时的起始偏航角 */
  float    place_start_yaw     = 0.0f;     /* 终点开始掉头时的起始角 */
  uint32_t red_stop_start_ms   = 0u;       /* 进入红/黄灯停车的起始时刻（ms）*/
  uint32_t last_light_check_ms = 0u;
  MissionGreenFilter_t green_filter = {0}; /* 红灯停车中至少两帧有效绿灯才提前放行 */
  bool     red_timed_out       = false;    /* 超时强制放行锁：防同一红/黄灯下一拍再次刹停，收到绿灯后解除 */
  bool     red_stop_consumed   = false;    /* 本轮自动只允许停一次：视觉延迟的后续红帧不能再触发第二次 Red_Stop */
  Model_t prev_model = Chassis_Control;
  SimpleFollowState simple_follow = {0};
  bool     place_wait_active   = false;    /* 已发 arm_place_request，等本次放物回执 */
  uint32_t place_receipt_base  = 0u;

  for(;;)
  {
    /* ---- 非循迹模式：彻底隔离循迹/路口/环岛/终点动作，切出时清残留 ---- */
    if (model != Gray_Scale) {
      if (prev_model == Gray_Scale) {
        motion            = None;
        rb_flip           = 0;
        roundabout        = 0;
        final_check       = 0;
        finish_locked     = 0u;
        start_pad_clear_cnt = 0u;
        turn_fwd_cnt        = 0u;
        red_stop_start_ms   = 0u;
        red_timed_out       = false;
        vision_stats.red_timed_out = 0u;
        simple_follow.active = false;
        place_wait_active    = false;
        arm_place_request    = false;       /* 仅撤销尚未被舵机任务取走的请求 */
        vx = vy = omega     = 0.0f;
        taskENTER_CRITICAL();
        rb_lock         = 0u;
        rb_done         = 0u;
        rb_yaw_delta    = 0.0f;
        rb_net          = 0.0f;
        rb_straight_cnt = 0u;
        rb_gz_lpf       = 0.0f;
        for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
        taskEXIT_CRITICAL();
      }

      if (model == Chassis_Control && Mission_ManualControlAllowed()) {
        /* ---- 遥控底盘 200Hz 航向保持角度环（解决麦轮左右平移偏航）---- */
        if (prev_model != Chassis_Control) {
          rc_yaw_locked    = 0u;
          rc_yaw_settle    = 0u;
          rc_target_yaw    = yaw_angle;
          PID_reset(&pid_yaw);
        }

        float cmd_vx, cmd_vy, cmd_w;
        taskENTER_CRITICAL();
        cmd_vx = rc_cmd_vx;
        cmd_vy = rc_cmd_vy;
        cmd_w  = rc_cmd_omega;
        taskEXIT_CRITICAL();

        float out_omega = 0.0f;

        if (fabsf(cmd_w) > 1e-4f) {
          /* ① 正在主动打转向：完全让位给遥控器，刷新惯性稳定计时 */
          out_omega        = cmd_w;
          rc_yaw_locked    = 0u;
          rc_yaw_settle    = RC_YAW_SETTLE_TICKS;
          rc_target_yaw    = yaw_angle;
          PID_reset(&pid_yaw);
        } else if (fabsf(cmd_vx) > 1e-4f || fabsf(cmd_vy) > 1e-4f) {
          /* ② 前后/左右平移且未打转向：启用角度环锁航向纠偏 */
          if (imu_ready && !imu_fault) {
            if (rc_yaw_settle > 0u) {
              rc_yaw_settle--;
              rc_target_yaw    = yaw_angle;
              PID_reset(&pid_yaw);
            } else {
              if (!rc_yaw_locked) {
                rc_target_yaw = yaw_angle;
                rc_yaw_locked = 1u;
                PID_reset(&pid_yaw);
              }
              out_omega        = PID_CalcYaw(&pid_yaw, rc_target_yaw, yaw_angle,
                                             imu_gz_real, RC_YAW_DEADBAND, false);
            }
          } else {
            /* IMU 未就绪或故障时退化为纯手动，保证遥控不断控 */
            rc_yaw_locked    = 0u;
            out_omega        = 0.0f;
          }
        } else {
          /* ③ 所有摇杆回中：停稳不微调防抖，解除锁定 */
          rc_yaw_locked    = 0u;
          if (rc_yaw_settle > 0u) rc_yaw_settle--;
          rc_target_yaw    = yaw_angle;
          PID_reset(&pid_yaw);
        }

        float rpm[4];
        Chassis_decode(cmd_vx * SPEED_SCALE, cmd_vy * SPEED_SCALE, out_omega * SPEED_SCALE, rpm);
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < 4; i++) target_rpm[i] = rpm[i];
        taskEXIT_CRITICAL();
      } else {
        /* INIT/STARTING 或 Arm_Control：底盘目标必须为 0，PID 任务保持刹车。 */
        rc_yaw_locked    = 0u;
        rc_yaw_settle    = 0u;
        PID_reset(&pid_yaw);
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
        taskEXIT_CRITICAL();
      }

      prev_model = model;
      osDelay(5);
      continue;
    }

    /* 简单循迹是独立外部分支：只跑灰度，不读视觉/IMU/任务 phase。 */
    if (mission_state == MISSION_MANUAL_FOLLOW) {
      if (prev_model != Gray_Scale) {
        rc_yaw_locked = 0u;
        rc_yaw_settle = 0u;
        PID_reset(&pid_yaw);
      }
      simple_follow_step(&simple_follow, prev_model != Gray_Scale);
      prev_model = model;
      osDelay(5);
      continue;
    }
    if (mission_state != MISSION_AUTO_RUN) {
      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
      taskEXIT_CRITICAL();
      prev_model = model;
      osDelay(5);
      continue;
    }

    /* 进入循迹前确保遥控角度环已复位 */
    if (prev_model != Gray_Scale) {
      rc_yaw_locked    = 0u;
      rc_yaw_settle    = 0u;
      PID_reset(&pid_yaw);
    }

    // 切入循迹模式：完整初始化所有循迹/环岛/终点状态
    if (prev_model != Gray_Scale) {
      last_light_check_ms = 0u;
      red_stop_start_ms = 0u;
      red_timed_out     = false;
      red_stop_consumed = false;
      Mission_GreenFilterReset(&green_filter, vision_stats.green);
      vision_stats.red_timed_out = 0u;
      Gray_Init();
      searching = search_done
      = find_cnt = white_cnt
      = search_cnt = 0;
      search_dir      = 1.0f;
      wait_cnt        = 0;
      corner_dir      = 0;
      search_hint     = 0;
      search_force    = 0;
      start_pad_clear_cnt = 0u;
      turn_fwd_cnt        = 0u;
      turn_start_yaw      = 0.0f;
      place_start_yaw     = 0.0f;
      motion_cnt          = MOTION_ACTION_TICKS;
      yaw_raw = last_omega = 0.0f;
      hold_check        = 0;              // 未武装（等 0x14/0x05 出现才置 1）
      hold_cnt          = 100;            // 保向窗口 100 拍 = 0.5 秒
      final_check       = 0;              // 终点确认
      finish_locked     = 0u;             // 解除终点锁
      place_wait_active = false;
      place_receipt_base = 0u;
      roundabout        = 0;              // 环岛触发标志
      rb_flip           = 0;              // 环岛强制直行拍数
      corner_line_ticks = 0u;
      taskENTER_CRITICAL();
      yaw_angle       = 0.0f;
      rb_yaw_prev     = 0.0f;
      rb_yaw_origin   = 0.0f;
      rb_yaw_delta    = 0.0f;
      rb_lock         = 0u;
      rb_done         = 0u;
      rb_net          = 0.0f;
      rb_straight_cnt = 0u;
      rb_gz_lpf       = 0.0f;
      taskEXIT_CRITICAL();

      phase  = phase0;
      motion = Straight;
      system = Active;
    }

    // 环岛动作（全程唯一环岛：仅在 phase1 陀螺仪转满一圈后强制直行出弯，并彻底清理残留）
    if (roundabout) {
      roundabout = 0;
      if (motion == None && !finish_locked && phase == phase1 && !rb_done) {
        rb_flip      = RB_FLIP_TICKS;          /* 启动 N 拍强制直行 */
        rb_done      = 1u;                     /* 唯一环岛已完成，锁死防二次误触发 */
        searching    = 0u;
        search_done  = 0u;
        search_force = 0u;
        find_cnt     = 0u;
        white_cnt    = 0u;
        wait_cnt     = 0u;
        corner_dir   = 0;
        search_hint  = 0;
        hold_check   = 0u;
        hold_cnt     = 100u;
        last_omega   = 0.0f;
        Gray_BiasReset();
      } else {
        USART_Vision_SetLightEnabled(0u);
        taskENTER_CRITICAL();
        rb_lock         = 0u;
        rb_net          = 0.0f;
        rb_straight_cnt = 0u;
        taskEXIT_CRITICAL();
      }
    }

    /* 重复红黄灯不续时，超时放行后等绿灯解除防重停锁。 */
    if (vision_light_enabled && !finish_locked) {
      taskENTER_CRITICAL();
      uint32_t now = HAL_GetTick();
      uint32_t gap = now - (last_light_check_ms ? last_light_check_ms : vision_stats.gate_ms);
      if (gap > vision_stats.max_control_gap_ms) vision_stats.max_control_gap_ms = gap;
      last_light_check_ms = now;
      const uint8_t light = vision_light;
      /* 至少两帧有效 'r'（允许夹杂 unknown）且间隔≤1500ms才提前放行；红/黄仍单帧立即停。 */
      const bool green = Mission_GreenReleaseConfirmed(&green_filter, light,
                                                       vision_stats.green, now);
      if (green) red_timed_out = false;

      /* 红灯/黄灯只停一次：第一帧有效 'e' 消耗本轮唯一停车机会。
 不论之后是绿灯提前放行，还是停满7秒兜底放行，后续再收到延迟红帧/绿灯后残留红帧
         都只更新诊断，不再进入 Red_Stop，避免已经过灯后卡顿一下。 */
      if (light == 'e' && motion == None && !red_timed_out && !red_stop_consumed) {
        red_stop_start_ms = now;
        red_stop_consumed = true;
        vision_stats.stops++;
        motion = Red_Stop;
        system = Inactive;
    } else if (motion == Red_Stop &&
               (green || Mission_RedStopHoldElapsed(now, red_stop_start_ms))) {
        if (green) vision_stats.green_resumes++;
        else vision_stats.timeout_resumes++;
        red_timed_out = !green;
        motion = None;
        system = Active;
      }
      vision_stats.red_timed_out = red_timed_out ? 1u : 0u;
      taskEXIT_CRITICAL();
    }

    /* 先完成模式切换再等待，保证 IMU 校准期间退出循迹也会清掉路线。
       先把四轮目标一起清零，再刹车，避免高优先级 PID 抢占时沿用旧速度。 */
    if (!imu_ready || motion == Red_Stop ||
        (phase == phase0 && (!arm_ready_for_route() || !vision_route))) {
      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
      taskEXIT_CRITICAL();
      Motor_Brake();
      prev_model = model;
      osDelay(5);
      continue;   /* 不消耗起步或出环直行拍数 */
    }

    if (phase == phase0 && !vision_start.depart_ms) vision_start.depart_ms = HAL_GetTick();
    bool exit_near_center_follow = false;
    if (system == Active) {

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
        /* 只记录本拍近中心循迹；出环直行盖写的最后一拍也不启用该缩放。 */
        exit_near_center_follow = (rb_flip == 0u) &&
            (Gray == 0x02u || Gray == 0x04u || Gray == 0x06u ||
             Gray == 0x08u || Gray == 0x0Cu);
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

        /* 先完成特殊图样保向，再由最终 omega 计算 vy，避免横向与旋转方向不一致 */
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

        vx = 0.1f;
        vy = omega * K_Y;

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
        // 首次五路全黑：立即执行起步前锁定的路线，保留原来的转弯定位距离。
        if (phase == phase0) {
          uint8_t route = vision_route;
          yaw_raw       = yaw_angle;
          rb_yaw_origin = yaw_angle;
          white_cnt     = 0;
          phase         = phase1;
          if (route == 'w') {
            /* 二道直接交还循迹，避免盲走越过第一个直角。 */
            motion = None;
            vx     = 0.1f;
            vy     = 0.0f;
            omega  = 0.0f;
          } else {
            /* 保留视觉原始数字。红方 K8：1 左 3 右；蓝方 K3：1 右 3 左。 */
            const bool left = (track_field == FIELD_RED) ? (route == 'n') : (route == 'h');
            motion         = left ? Left : Right;
            turn_fwd_cnt   = TURN90_FWD_TICKS;
            turn_start_yaw = yaw_angle;
            motion_cnt     = TURN90_MAX_TICKS;
            system         = Inactive;
          }
        } else if (phase == phase1) {                 // 路口正常行驶：朝 yaw_raw 修正航向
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
        } else if (phase == phase2) {                 // 终点：转 180° → 倒车 → 放物块
          white_cnt     = 0;
          search_hint   = 0;                          // 终点不做搜索
          corner_dir    = 0;
          system        = Inactive;
          finish_locked = 1u;                         // 锁定终点流程，禁止视觉/环岛打断
          USART_Vision_SetLightEnabled(0u);
          roundabout    = 0;
          rb_flip       = 0;

          if (motion != Turn_around && motion != Backward) {
            place_start_yaw = yaw_angle;
            yaw_raw         = yaw_angle + PLACE_TURN_DEG;
            motion          = Turn_around;
            motion_cnt      = PLACE_TURN_MAX_TICKS;   // 超时保护
          }
        }
      }

      //直角判定：11100(0x1C)=右  00111(0x07)=左，继续前进
      if (Gray == 0x1C || Gray == 0x07) {
        corner_dir = (Gray == 0x1C) ? 1 : -1;
        vx = 0.1f;
        omega = 0.0f;
        vy = 0.0f;
        if (wait_cnt == 0) wait_cnt = 100;         // 延迟判定窗口
      }

      if (wait_cnt) {
        wait_cnt--;
        if (Gray == 0x00) {
          search_hint = (corner_dir > 0) ? 1 : -1;
        }
        if (wait_cnt <= 0) {
          wait_cnt   = 0;
          corner_dir = 0;
        }
      }
    }

    // 路口 / 终点动作（仅在 Gray_Scale 内执行）
    if (motion != None) {
      system = Inactive;             // 动作期间不走循迹

      if (motion == Left || motion == Right) {
        /* ① 先往前走一小段，把车体旋转中心送到路口横线上 */
        if (turn_fwd_cnt > 0u) {
          turn_fwd_cnt--;
          omega = 0.0f;
          vx    = 0.1f;
          vy    = 0.0f;
        } else {
          /* ② 陀螺仪闭环原地精准转 90°（最后 20° 半速收尾防过冲）*/
          if (motion_cnt > 0) motion_cnt--;
          float turned = fabsf(yaw_angle - turn_start_yaw);

          if ((!imu_fault && turned >= (TURN90_DEG - TURN90_YAW_TOL)) || motion_cnt <= 0) {
            Motor_Brake();
            last_omega   = 0.0f;
            searching    = 0u;
            search_done  = 0u;
            search_force = 0u;
            find_cnt     = 0u;
            white_cnt    = 0u;
            wait_cnt     = 0u;
            corner_dir   = 0;
            search_hint  = 0;
            Gray_BiasReset();
            yaw_raw      = yaw_angle;                /* 刷新 phase1 航向基准为转完 90° 后的新朝向 */
            motion_cnt   = MOTION_ACTION_TICKS;
            motion       = None;
            system       = Active;
          } else {
            float w_mag = (turned > (TURN90_DEG - 20.0f)) ? (TURN90_OMEGA * 0.5f) : TURN90_OMEGA;
            omega = (motion == Left) ? -w_mag : w_mag;
            vx    = 0.0f;
            vy    = 0.0f;
          }
        }
      } else {
        if (motion_cnt > 0) motion_cnt--;

        if (motion == Straight) {
          omega = 0.0f;
          vx = 0.1f;
          vy = 0.0f;
          /* 起步驶离红/蓝启动垫期间：一旦连续 4 拍(20ms)检测到白底上的居中单线，
             说明已离开彩色启动垫，立即结束盲走交还灰度循迹，防止遥控开回停靠偏前时盲冲跨过十字路口 */
          if (phase == phase0) {
            uint8_t g = Gray_GetState();
            if (g == 0x04u || g == 0x06u || g == 0x0Cu) {
              start_pad_clear_cnt++;
              if (start_pad_clear_cnt >= 4u) {
                start_pad_clear_cnt = 0u;
                Gray_Init();             /* 内部同时将 motion 置为 None */
                motion_cnt = MOTION_ACTION_TICKS;
                system     = Active;
              }
            } else {
              start_pad_clear_cnt = 0u;
            }
          }
        } else if (motion == Turn_around) {
          float turned = fabsf(yaw_angle - place_start_yaw);

          if (!imu_fault && turned >= (PLACE_TURN_DEG - PLACE_YAW_TOL)) {
            motion     = Backward;
            motion_cnt = PLACE_BACK_TICKS;           // 固定倒车时长
            omega      = 0.0f;                       // 立刻切换倒车速度，避免多转一拍
            vx         = -0.05f;
            vy         = 0.0f;
          } else if (motion_cnt <= 0) {
            if (!imu_fault && turned >= PLACE_FALLBACK_DEG) {
              /* 已转过绝大部分角度（如低电量略差几度）→ 允许进倒车放物块 */
              motion     = Backward;
              motion_cnt = PLACE_BACK_TICKS;
              omega      = 0.0f;
              vx         = -0.05f;
              vy         = 0.0f;
            } else {
              /* 真正掉头失败（未转满 120° 或 IMU 故障）→ 急停锁死，禁止盲目倒车错放物块 */
              motion_cnt = MOTION_ACTION_TICKS;
              Motor_Brake();
              motion     = None;
              system     = Inactive;
            }
          } else {
            /* 固定单向旋转，避免 ±180° 边界跳变起步抖动 */
            omega = -PLACE_OMEGA;
            vx    = 0.0f;
            vy    = 0.0f;
          }
        } else if (motion == Backward) {
          omega = 0.0f;
          vx    = -0.05f;
          vy    = 0.0f;
        }

        if (motion_cnt <= 0) {
          motion_cnt = MOTION_ACTION_TICKS;
          if (motion == Backward) {
            /* 倒车结束 → 结算放物块；保持失能与 finish_locked，否则门一开 phase2 会重新触发掉头 */
            final_check = 1;
            Motor_Brake();
            motion = None;
            system = Inactive;
          } else if (finish_locked) {
            motion = None;
            system = Inactive;
          } else {
            motion = None;
            system = Active;
          }
        }
      }
    }

    if (final_check) {
      final_check = 0;
      Motor_Brake();
      taskENTER_CRITICAL();
      place_receipt_base = arm_place_complete_count;  /* 先记基线，再发布本次放物请求 */
      arm_place_request = true;                /* 龙门抬起 + 夹爪松开 */
      taskEXIT_CRITICAL();
      place_wait_active = true;                /* final_check 只是请求，完成必须等舵机回执 */
      motion = None;
      system = Inactive;
    }

    /* AUTO_RUN 终点等待：保持刹车，直到 Servo_Control 完成本次放物并累加回执。 */
    if (place_wait_active) {
      vx = vy = omega = 0.0f;
      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4u; i++) target_rpm[i] = 0.0f;
      taskEXIT_CRITICAL();
      Motor_Brake();

      if ((uint32_t)arm_place_complete_count != place_receipt_base &&
          mission_state == MISSION_AUTO_RUN) {
        bool completed = false;
        taskENTER_CRITICAL();
        if (mission_state == MISSION_AUTO_RUN && Mission_MarkAutoDone(HAL_GetTick())) {
          completed = true;
          place_wait_active = false;
          vx = vy = omega = 0.0f;
          for (unsigned i = 0; i < 4u; i++) target_rpm[i] = 0.0f;
          model = Chassis_Control;
          motion = None;
          finish_locked = 0u;
          system = Active;
        }
        taskEXIT_CRITICAL();
        if (completed) {
          USART_Vision_ResetState();
          Motor_Brake();
          prev_model = Gray_Scale;   /* 下一拍非循迹清理自动残留，并恢复待命手动 */
          osDelay(5);
          continue;
        }
      }
      prev_model = model;
      osDelay(5);
      continue;
    }

    if (rb_flip) {
      rb_flip--;
      if (rb_flip == 0) {
        corner_origin = yaw_angle;
        corner_line_ticks = 0u;
        vision_stats.straight_end_ms = HAL_GetTick();
        taskENTER_CRITICAL();
        rb_lock         = 0u;
        rb_net          = 0.0f;
        rb_straight_cnt = 0u;
        taskEXIT_CRITICAL();
      }
      if (motion == None && !finish_locked && gray_state != All_Black) {
        omega        = 0.0f;
        vx           = 0.1f;
        vy           = 0.0f;
        searching    = 0u;
        search_force = 0u;
        find_cnt     = 0u;
        white_cnt    = 0u;
        wait_cnt     = 0u;
        corner_dir   = 0;
        search_hint  = 0;
        last_omega   = 0.0f;
        Gray_BiasReset();
        phase        = phase2;
      }
    } else if (rb_done && phase == phase2 && !finish_locked && !vision_light_enabled &&
               !mission_vision_fallback) {
      float delta = yaw_angle - corner_origin;
      vision_stats.corner_deg = delta;
      bool on_line = !imu_fault && system == Active && motion == None &&
                     !searching && !search_done && (gray_state == Middle || exit_near_center_follow) &&
                     Gray != 0x00u && Gray != 0x1Fu;
      if (light_corner_complete(delta, on_line, &corner_line_ticks)) {
        USART_Vision_SetLightEnabled(1u);
      }
    }

    {
      float rpm[4];
      /* 只缩放最终轮速目标：前进速度、原始循迹量和失线找线阈值保持不变。 */
      const bool damp_exit_straight = exit_near_center_follow && phase == phase2 && rb_done &&
          rb_flip == 0u && motion == None && system == Active && !finish_locked &&
          !searching && wait_cnt == 0u && search_hint == 0;
      const float correction_scale = damp_exit_straight ? EXIT_STRAIGHT_CORRECTION_SCALE : SPEED_SCALE;
      Chassis_decode(vx * SPEED_SCALE, vy * correction_scale, omega * correction_scale, rpm);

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
    /* 始终解析/边沿跟踪；是否允许执行由 mission 门控决定（初始化按住不误触）。 */
    RC_Judge();
    Mission_InitTick(HAL_GetTick(), Arm_ready && imu_ready && !servo_busy,
                     USART_Vision_ReadyFresh(HAL_GetTick()));
    USART_Vision_StartDMA();          // DMA 停了就安全重挂（同时屏蔽 HT 半传输中断）
    USART_Vision_Service();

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
  /* 通信失败时持续重试，绝不假装 imu_ready = 1 */
  while (!IMU_Init() || !IMU_Calibrate()) {
    imu_ready = 0;
    osDelay(200);
  }
  /* Infinite loop */
  for(;;)
  {
    IMU_Update();           // 更新偏转角度

    /* 岔路纠偏可能短暂反转，保留带符号积分，只在持续直行时清零。 */
    {
      float d = yaw_angle - rb_yaw_prev;     /* 本拍转角（度）：左转(CCW)>0，右转(CW)<0 */
      rb_yaw_prev  = yaw_angle;
      rb_yaw_delta = yaw_angle - rb_yaw_origin;

      if (mission_state == MISSION_AUTO_RUN &&
          model == Gray_Scale && system == Active && motion == None &&
          !finish_locked && phase == phase1 && rb_lock == 0u && rb_done == 0u) {
        if (gray_state != All_Black && !search_done &&
            (gray_state != All_White || !searching || fabsf(rb_net) >= 45.0f)) {
          rb_net += d;

          rb_gz_lpf += (imu_gz_real - rb_gz_lpf) * 0.10f;
          if (fabsf(rb_gz_lpf) < RB_STRAIGHT_DPS) {
            if (rb_straight_cnt < RB_STRAIGHT_TICKS) rb_straight_cnt++;
            if (rb_straight_cnt >= RB_STRAIGHT_TICKS) {
              rb_net = 0.0f;                 /* 确认进入长直道，清零普通弯道历史转角 */
            }
          } else {
            rb_straight_cnt = (rb_straight_cnt > 2u) ? (uint16_t)(rb_straight_cnt - 2u) : 0u;
          }

          /* 同向已连续入环转过 >=240° 且与异向不反号，同时净航向已回到竖直出环切线方向（±352°）*/
          if (fabsf(rb_net) >= RB_MIN_ARC_DEG &&
              ((rb_net < 0.0f && rb_yaw_delta <= -RB_EXIT_YAW_DEG) ||
               (rb_net > 0.0f && rb_yaw_delta >=  RB_EXIT_YAW_DEG))) {
            /* 这里只发布出环事件。强制直行结束后另算直角弯。 */
            taskENTER_CRITICAL();
            if (mission_state == MISSION_AUTO_RUN &&
                model == Gray_Scale && system == Active && motion == None &&
                !finish_locked && phase == phase1 && !rb_done && !rb_lock) {
              rb_lock         = 1u;
              rb_net          = 0.0f;
              rb_straight_cnt = 0u;
              roundabout      = 1u;
            }
            taskEXIT_CRITICAL();
          }
        }
      } else {
        rb_straight_cnt = 0u;
        rb_gz_lpf       = 0.0f;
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
    if (model == Arm_Control) {                       // 控制机械臂期间底盘主动刹车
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
        float out_l1 = PID_Calc(&pid_l1, target_rpm[0], rpm_l1);
        float out_l2 = PID_Calc(&pid_l2, target_rpm[1], rpm_l2);
        float out_r1 = PID_Calc(&pid_r1, target_rpm[2], rpm_r1);
        float out_r2 = PID_Calc(&pid_r2, target_rpm[3], rpm_r2);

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
  static bool clamp_closed  = false;   /* false = 放松(1000)，true = 加紧(2200) */
  static uint32_t last_refresh_ms = 0; /* 上次读回真实位置的时刻 */
  static uint8_t force_fold_failures = 0u;
  static uint8_t place_failures = 0u;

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
      servo_busy = true;                       /* 先置忙，再清请求，避免底盘在两次赋值之间抢跑 */
      arm_force_fold_request = 0;
      if (Arm_Gantry_Switch(gantry_down_position)) {
        gantry_folded = true;
        force_fold_failures = 0u;
      } else {
        gantry_folded = false;
        /* 掉线/读回失败不谎报已收起；允许有限重试，失败期间底盘保持刹车。 */
        if (++force_fold_failures < 3u) arm_force_fold_request = true;
      }
      servo_busy = false;
    }

    /* ---- ② 龙门 收起 ⇄ 放开（K5 / bit2）---- */
    if (arm_toggle_gantry_request) {
      servo_busy = true;
      arm_toggle_gantry_request = 0;
      bool fold = !gantry_folded;
      gantry_folded = Arm_Gantry_Switch(fold ? gantry_down_position : gantry_up_position) && fold;
      servo_busy = false;
    }

    /* ---- ③ 夹爪 加紧 ⇄ 放松（K4 / bit1）---- */
    if (arm_toggle_clamp_request) {
      arm_toggle_clamp_request = 0;
      servo_busy = true;
      if (Arm_Clamp_Switch(clamp_closed ? clamp_open_position : clamp_close_position)) {
        clamp_closed = !clamp_closed;
      }
      servo_busy = false;
    }

    /* ---- ④ 终点放物块：龙门抬起 + 夹爪松开 ---- */
    if (arm_place_request) {
      arm_place_request = 0;
      servo_busy = true;
      const bool gantry_ok = Arm_Gantry_Switch(gantry_up_position);
      const bool clamp_ok  = Arm_Clamp_Switch(clamp_open_position);
      servo_busy = false;
      if (gantry_ok) gantry_folded = false;
      if (clamp_ok) clamp_closed = false;
      if (gantry_ok && clamp_ok) {
        place_failures = 0u;
        /* 两个动作都结束且读回成功，才发布放物完成回执。 */
        arm_place_complete_count++;
      } else if (++place_failures < 3u) {
        /* 读回失败不发布回执：有限重试，最终失败则底盘继续等待/刹车，由人接管。 */
        arm_place_request = true;
      }
    }

    /* ---- ⑤ 空闲时读回真实位置 + 把 P 夹进机械极限 ----
       摇杆是增量累加，久了一定会漂；定期用真实位置重设软件目标。
       仅在机械臂模式且手已松开时执行，避免循迹期间周期占用舵机总线。 */
    if (model == Arm_Control &&
        (uint32_t)(HAL_GetTick() - last_refresh_ms) >= 500u) {
      last_refresh_ms = HAL_GetTick();
      Arm_RefreshPosition();
    }

    osDelay(15);
  }
  /* USER CODE END Servo_Control */
}


/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void vApplicationStackOverflowHook(TaskHandle_t xTask, signed char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  Motor_EmergencyBrake();
  taskDISABLE_INTERRUPTS();
  for (;;) {}
}
/* USER CODE END Application */
