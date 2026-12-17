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
#include "Remote_Control.h" 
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
#define STOP_SETTLE_TICKS    40u    // 路口停车消抖拍数（40 × 5ms = 200ms），等急刹点头完全停稳后再采视觉帧

/* ★ 红蓝方 1/3 道转向镜像开关：
   0 = 车视角固定：1('n')左转、2('w')直行、3('h')右转（当前蓝方实测约定）
   1 = 左右镜像互换：1('n')右转、2('w')直行、3('h')左转（若红方镜像场 1/3 需对调则改 1）*/
#define FIELD_MIRROR_1_3     0

/* ★ 路口左/右转（视觉数字 1/3）：先往前走一小段让车中心压到横线上，再靠陀螺仪原地精准转 90° */
#define TURN90_FWD_TICKS     110u   /* 转向前的直行拍数：110 × 5ms = 0.55s（约前进 11cm；不够往前加大、走过头减小）*/
#define TURN90_DEG           90.0f  /* 路口目标转角（度）*/
#define TURN90_YAW_TOL       3.0f   /* 到位提前量（度），抵消刹车惯性防过冲 */
#define TURN90_OMEGA         1.2f   /* 原地转 90° 角速度（最后 20° 自动半速收尾）*/
#define TURN90_MAX_TICKS     400    /* 转 90° 超时保护：400 × 5ms = 2.0s */

/* ★ 环岛识别（全程唯一环岛，仅在 phase1 生效，兼容 1/2/3 三道及红蓝镜像地图）：
   为什么不能用"反向角速度清零 rb_net"或把阈值调到 >=400°：
   1) 圆环 7 点钟（三道汇合入口岔路）和 9 点钟（出环切线岔路）外侧都有支线，灰度巡线扫过岔路会产生
      短暂反向纠偏脉冲；一旦带反向清零，rb_net 会在 7 点/9 点钟被反复清零，导致永远攒不够阈值而死循环转圈；
   2) 真实一圈物理 360° 在固定 5ms 积分下约为 350°~355°：
      - 以十字路口竖直朝上基准角 rb_yaw_origin 为零点，1/2/3 三道无论中间怎么拐，入环切点朝向均为 ±40°，
        绕完一圈回到 9 点钟（红方 3 点钟）竖直出环切线时，净航向变化 |yaw_angle - rb_yaw_origin| 恒为 ~352°~355°；
      - 同时要求连续弯道净转角 |rb_net| >= 240°（无反向清零，仅长直道清零），确保一定已在圆环内。 */
#define RB_MIN_ARC_DEG     240.0f  /* 圆环连续弯道最少净转角（兼容 1 道汇合点 +85° 反拐抵扣后 ~307° > 240°）*/
#define RB_EXIT_YAW_DEG    352.0f  /* 相对路口竖直朝向的出环净航向阈值（与此前 2 道完美出弯的 -355° 对齐）*/
#define RB_FLIP_TICKS      150u    /* 触发后强制直行拍数：150 × 5ms = 0.75s */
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
volatile float    rb_yaw_origin   = 0.0f;  /* 路口竖直朝上基准航向（度，Live Watch 可看）*/
volatile float    rb_yaw_delta    = 0.0f;  /* 相对路口基准的当前净航向角（度，Live Watch 可看）*/
volatile float    rb_net          = 0.0f;  /* 连续弯道净转角（无反向清零，Live Watch 可看）*/
static   uint16_t rb_straight_cnt = 0u;    /* 连续直行拍数（达到阈值清零 rb_net）*/
static   float    rb_gz_lpf       = 0.0f;  /* 低通角速度（°/s），滤除直道循迹左右微摆 */
static volatile uint8_t rb_lock   = 0u;    /* 1 = 已触发；由 Chassis_control 在强制直行结束时清零 */
static volatile uint8_t rb_done   = 0u;    /* 1 = 全程唯一环岛已完成，锁死防二次误触发 */
static volatile uint8_t searching   = 0u;  /* 1 = 正在丢线兜圈找线 */
static volatile uint8_t search_done = 0u;  /* 1 = 丢线找线超时已停车 */
volatile int Arm_ready = 0;              // 上电初始化只跑一次
volatile int final_check = 0;
volatile float rc_target_yaw = 0.0f;     /* 遥控航向保持的目标角（度，Live Watch 可看）*/
volatile float rc_yaw_omega_out = 0.0f;  /* 遥控角度环本拍输出的纠偏 omega（Live Watch 可看）*/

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
  int motion_cnt               = MOTION_ACTION_TICKS; // 路口转向动作持续时间（5ms/拍）
  int stop_cnt                 = 1000;
  static uint16_t rb_flip      = 0;        // 环岛反转剩余拍数，0 = 不反转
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
  uint8_t  stop_settle_cnt     = 0u;       /* 路口刚停下时的消抖倒计时 */
  uint8_t  start_pad_clear_cnt = 0u;       /* 起步离开蓝/红启动垫压上正常单线的确认计数 */
  uint16_t turn_fwd_cnt        = 0u;       /* 路口左/右转前的直行倒计时（5ms/拍）*/
  float    turn_start_yaw      = 0.0f;     /* 路口开始左/右转时的起始偏航角 */
  float    place_start_yaw     = 0.0f;     /* 终点开始掉头时的起始角 */
  Model_t prev_model = Chassis_Control;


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
        vision_motion_new = 0u;
        stop_settle_cnt     = 0u;
        start_pad_clear_cnt = 0u;
        turn_fwd_cnt        = 0u;
        USART_Vision_ResetState();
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

      if (model == Chassis_Control) {
        /* ---- 遥控底盘 200Hz 航向保持角度环（解决麦轮左右平移偏航）---- */
        if (prev_model != Chassis_Control) {
          rc_yaw_locked    = 0u;
          rc_yaw_settle    = 0u;
          rc_target_yaw    = yaw_angle;
          rc_yaw_omega_out = 0.0f;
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
          rc_yaw_omega_out = 0.0f;
          PID_reset(&pid_yaw);
        } else if (fabsf(cmd_vx) > 1e-4f || fabsf(cmd_vy) > 1e-4f) {
          /* ② 前后/左右平移且未打转向：启用角度环锁航向纠偏 */
          if (imu_ready && !imu_fault) {
            if (rc_yaw_settle > 0u) {
              rc_yaw_settle--;
              rc_target_yaw    = yaw_angle;
              rc_yaw_omega_out = 0.0f;
              PID_reset(&pid_yaw);
            } else {
              if (!rc_yaw_locked) {
                rc_target_yaw = yaw_angle;
                rc_yaw_locked = 1u;
                PID_reset(&pid_yaw);
              }
              out_omega        = PID_CalcYaw(&pid_yaw, rc_target_yaw, yaw_angle,
                                             imu_gz_real, RC_YAW_DEADBAND, false);
              rc_yaw_omega_out = out_omega;
            }
          } else {
            /* IMU 未就绪或故障时退化为纯手动，保证遥控不断控 */
            rc_yaw_locked    = 0u;
            rc_yaw_omega_out = 0.0f;
            out_omega        = 0.0f;
          }
        } else {
          /* ③ 所有摇杆回中：停稳不微调防抖，解除锁定 */
          rc_yaw_locked    = 0u;
          if (rc_yaw_settle > 0u) rc_yaw_settle--;
          rc_target_yaw    = yaw_angle;
          rc_yaw_omega_out = 0.0f;
          PID_reset(&pid_yaw);
        }

        float rpm[4];
        Chassis_decode(cmd_vx * SPEED_SCALE, cmd_vy * SPEED_SCALE, out_omega * SPEED_SCALE, rpm);
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < 4; i++) target_rpm[i] = rpm[i];
        taskEXIT_CRITICAL();
      } else {
        /* Arm_Control：复位遥控角度环状态 */
        rc_yaw_locked    = 0u;
        rc_yaw_settle    = 0u;
        rc_yaw_omega_out = 0.0f;
        PID_reset(&pid_yaw);
      }

      prev_model = model;
      osDelay(5);
      continue;
    }

    /* 进入循迹前确保遥控角度环已复位 */
    if (prev_model != Gray_Scale) {
      rc_yaw_locked    = 0u;
      rc_yaw_settle    = 0u;
      rc_yaw_omega_out = 0.0f;
      PID_reset(&pid_yaw);
    }

    if (!imu_ready) {
      Motor_Brake();
      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
      taskEXIT_CRITICAL();
      osDelay(5);
      continue;
    }

    // 切入循迹模式：完整初始化所有循迹/环岛/终点状态
    if (prev_model != Gray_Scale) {
      Gray_Init();
      searching = search_done
      = find_cnt = white_cnt
      = search_cnt = 0;
      search_dir      = 1.0f;
      wait_cnt        = 0;
      corner_dir      = 0;
      search_hint     = 0;
      search_force    = 0;
      stop_cnt            = 1000;
      stop_settle_cnt     = 0u;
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
      vision_motion_new = 0u;
      USART_Vision_ResetState();
      roundabout        = 0;              // 环岛触发标志
      rb_flip           = 0;              // 环岛强制直行拍数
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

    /* 刚切入循迹且龙门正在收起时，原地刹停等龙门收完再发车：
       防止到十字路口时龙门横梁正扫过镜头干扰数字识别，同时避免四轮起步与舵机抢 8V/5A 电源 */
    if (phase == phase0 && (arm_force_fold_request || servo_busy)) {
      USART_Vision_ResetState();
      Motor_Brake();
      taskENTER_CRITICAL();
      for (unsigned i = 0; i < 4; i++) target_rpm[i] = 0.0f;
      taskEXIT_CRITICAL();
      prev_model = model;
      osDelay(5);
      continue;
    }

    /* 统一在 5ms 主循环消费视觉指令，避免中断中途改状态与循迹冲突抽风 */
    {
      uint8_t vcmd = vision_cmd;
      if (vcmd != 0u) {
        vision_cmd = 0u;
        if (!finish_locked && motion != Turn_around && motion != Backward) {
          if (vcmd == (uint8_t)'n' || vcmd == (uint8_t)'w' || vcmd == (uint8_t)'h') {
            /* 数字识别：仅在路口停稳消抖完成后（phase0 + Stop + stop_settle_cnt==0）生效 */
            if (phase == phase0 && motion == Stop && stop_settle_cnt == 0u) {
              Motion_t dir_1  = (FIELD_MIRROR_1_3 != 0) ? Right : Left;
              Motion_t dir_3  = (FIELD_MIRROR_1_3 != 0) ? Left  : Right;
              Motion_t chosen = (vcmd == (uint8_t)'n') ? dir_1 :
                                (vcmd == (uint8_t)'w') ? Straight : dir_3;
              phase = phase1;
              USART_Vision_ResetState();
              if (chosen == Left || chosen == Right) {
                /* 左/右转：先往前直走 TURN90_FWD_TICKS，再靠陀螺仪精准原地转 90° */
                motion         = chosen;
                turn_fwd_cnt   = TURN90_FWD_TICKS;
                turn_start_yaw = yaw_angle;
                motion_cnt     = TURN90_MAX_TICKS;
                system         = Inactive;
              } else {
                /* 数字 2（直行进二道）：与无屏幕超时一致，0 盲走直接交还灰度循迹！
                   phase1 的 All_Black 分支本身就会保向直行离开十字黑线，
                   避免 0.5s 盲冲直接越过二道开头仅 ~16cm 处的第一个右直角。 */
                turn_fwd_cnt   = 0u;
                motion         = None;
                system         = Active;
                omega          = 0.0f;
                vx             = 0.1f;
                vy             = 0.0f;
              }
            }
          } else if (vcmd == (uint8_t)'e') {
            /* 红/黄灯：严格仅在出环岛后的 phase2（隧道前）且正常循迹时生效，
               杜绝在 phase0/phase1 被二道正上方的红色点阵号码牌误触发永久刹死 */
            if (phase == phase2 && motion == None && rb_flip == 0u) {
              motion = Red_Stop;
              system = Inactive;
            }
          } else if (vcmd == (uint8_t)'r') {
            /* 绿灯：仅解除红灯停车 */
            if (motion == Red_Stop) {
              motion = None;
              system = Active;
            }
          }
        }
      }
    }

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
          if (motion != Stop) {
            USART_Vision_ResetState();                // 清空刹车前在途旧视觉帧
            stop_settle_cnt = STOP_SETTLE_TICKS;      // 留 200ms 停稳消抖窗口
          }
          motion        = Stop;
          yaw_raw       = yaw_angle;
          rb_yaw_origin = yaw_angle;                  // 记录路口竖直朝上基准航向，供环岛出弯对齐
          white_cnt     = 0;
          Motor_Brake();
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

    // 路口 / 红灯 / 终点动作（仅在 Gray_Scale 内执行）
    if (motion != None) {
      system = Inactive;             // 动作期间不走循迹

      if (vision_motion_new) {
        vision_motion_new = 0u;
        motion_cnt        = MOTION_ACTION_TICKS;     // 视觉新下发转向时强制重置完整时长
      }

      if (motion == Red_Stop) {
        /* 红/黄灯停车：无限等待绿灯，不超时自行起步 */
        Motor_Brake();
      } else if (motion == Stop) {
        Motor_Brake();
        if (stop_settle_cnt > 0u) {
          stop_settle_cnt--;
          USART_Vision_ResetState();   /* 停稳前持续清零旧帧与数字累计计数，只采停稳后的干净帧 */
        }
        if (stop_cnt > 0) {
          stop_cnt--;
        }
        if (stop_cnt <= 0) {         // 路口等待视觉超时 → 切 phase1 直行离开黑块
          stop_cnt        = 1000;
          stop_settle_cnt = 0u;
          USART_Vision_ResetState();
          motion          = None;
          phase           = phase1;
          system          = Active;
          omega           = 0.0f;
          vx              = 0.1f;
          vy              = 0.0f;
        }
      } else if (motion == Left || motion == Right) {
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
      arm_place_request = true;                /* 龙门抬起 + 夹爪松开 */
      motion = None;
      system = Inactive;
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
        taskENTER_CRITICAL();
        rb_lock         = 0u;
        rb_net          = 0.0f;
        rb_straight_cnt = 0u;
        taskEXIT_CRITICAL();
      }
    }
    if (rb_flip) {
      rb_flip--;
      if (rb_flip == 0) {
        USART_Vision_ResetState();             /* 清掉绕环岛扫过红屏攒下的红灯计数，再开放 phase2 红绿灯 */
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

    /* 不绑死 imu_ready：即使 IMU 上电故障，纯手动遥控底盘与机械臂依然完全可用 */
    if (Arm_ready) {
      RC_Judge();                     // 收帧 → 解包 → 控底盘/机械臂
    }

    USART_Vision_StartDMA();          // DMA 停了就安全重挂（同时屏蔽 HT 半传输中断）

    if (RC_rx_err) {
      RC_rx_err = 0u;
      USART_RC_FrameReset();                       /* 丢掉半帧，从头组帧 */
      (void)HAL_UART_AbortReceive(&huart5);        /* 把 RxState 强制拉回 READY */
    }
    if (huart5.RxState == HAL_UART_STATE_READY) {  /* 接收没挂上就补挂 */
      (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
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
  /* 通信失败时持续重试，绝不假装 imu_ready = 1 */
  while (!IMU_Init() || !IMU_Calibrate()) {
    imu_ready = 0;
    osDelay(200);
  }
  /* Infinite loop */
  for(;;)
  {
    IMU_Update();           // 更新偏转角度

    /* ==================== 环岛识别（全程唯一环岛，仅 phase1 生效，兼容 1/2/3 道与红蓝镜像场）====================
       1) 绝不做"反向角速度清零 rb_net"：圆环 7 点钟入口岔路与 9 点钟出口岔路外侧支线会引发灰度短暂反向纠偏，
          一旦反向清零会导致每圈在岔路处清零而无限转圈；用带符号 rb_net += d，正负抖动自然互相抵消、不丢总转角；
       2) 用相对十字路口竖直基准角 rb_yaw_origin 的净偏航角 rb_yaw_delta 对齐竖直出环切线（±352°）：
          无论走 1/2/3 哪条道，入环切点均为 ±40°，绕满一圈对准竖直出环线时 |yaw_angle - rb_yaw_origin| 恒为 ~352°~355°
          （不会像单独用 rb_net 那样因 3 道在 +40° 斜直道清零而在 -315° 提前 40° 飞出，也不会因阈值 >=400° 错过岔路死循环）。 */
    {
      float d = yaw_angle - rb_yaw_prev;     /* 本拍转角（度）：左转(CCW)>0，右转(CW)<0 */
      rb_yaw_prev  = yaw_angle;
      rb_yaw_delta = yaw_angle - rb_yaw_origin;

      if (model == Gray_Scale && system == Active && motion == None &&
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
            roundabout      = 1u;
            rb_net          = 0.0f;
            rb_straight_cnt = 0u;
            rb_lock         = 1u;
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
