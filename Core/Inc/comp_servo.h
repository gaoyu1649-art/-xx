/**
  ******************************************************************************
  * @file    comp_servo.h
  * @brief   机械臂组件层：三轴驱动 + 参数 + 状态
  ******************************************************************************
  *
  * 【分工】
  *   bsp_servo.c  协议层：把 #NNNPppppTtttt! 发到总线
  *   comp_servo.c 本层：算时长、阻塞等待、累加目标、维护状态
  *
  * 【两套控制入口】
  *   自动（阻塞）  Arm_Gantry_Switch / Arm_Clamp_Switch
  *   手动（非阻塞）Arm_RefreshStick + Arm_Gantry / Arm_Clamp / Arm_Lift
  ******************************************************************************
  */

#ifndef COMP_SERVO_H
#define COMP_SERVO_H

#include <stdbool.h>
#include "bsp_servo.h"

/* ==========================================================================
 * 每轴状态快照
 * ========================================================================== */

typedef struct {
    int servo_id;    /* 舵机 ID */
    int status;      /* SERVO_* 状态码 */
    int mode;        /* 读回来的工作模式 */
    int pos_now;     /* 当前位置（升降恒 -1，定时模式没有绝对位置）*/
    int pos_target;  /* 目标位置 */
    int pos_done;    /* 动作完成后的位置 */
    int pos_prev;    /* 上一拍位置 */
    int torque;      /* 扭矩相关（预留）*/
} ServoJg;

/* 状态码 */
enum {
    SERVO_ERR_INIT,
    SERVO_ERR_ID_DUP,
    SERVO_ERR_MODE,
    SERVO_ERR_POSITION,
    SERVO_ERR_PARAM,
    SERVO_ERR_OUT_OF_RANGE,
    SERVO_ERR_NOT_READY,
    SERVO_STATE_MOVING,
    SERVO_ERR_SEND,
    SERVO_ERR_FEEDBACK,
    SERVO_ERR_ABORT,
    SERVO_OK,
    SERVO_ERR_TORQUE,
    SERVO_STOP_FAIL,
    SERVO_LOW_VOLTAGE
};

/* ==========================================================================
 * 位置 / 时长参数（定义在 comp_servo.c）
 * ========================================================================== */

extern const int clamp_home_position;       /* 夹爪回位兜底 1500 */
extern const int gantry_up_position;        /* 龙门 放开 1500 */
extern const int gantry_down_position;      /* 龙门 收起 2450 */
extern const int clamp_open_position;       /* 夹爪 放松 1000 */
extern const int clamp_close_position;      /* 夹爪 加紧 2200 */
extern const int clamp_release_position;    /* 夹爪 放物块松开 1000 */

extern const unsigned gantry_ms_per_100_p;  /* 角度轴每 100 P 给多少 ms */
extern const unsigned arm_refresh_ms;       /* 发完帧的间隔 */

/* ==========================================================================
 * 全局状态
 * ========================================================================== */

extern volatile ServoJg g_arm_state[SERVO_AXIS_COUNT];   /* 三轴快照 */


/* 动作请求（Remote_Control 置位，Servo_Control 执行）*/
extern volatile bool arm_place_request;           /* 终点放物块：龙门抬起 + 夹爪松开 */
extern volatile bool arm_toggle_gantry_request;   /* bit4：龙门 收起 ⇄ 放开 */
extern volatile bool arm_toggle_clamp_request;    /* bit3：夹爪 加紧 ⇄ 放松 */
extern volatile bool arm_force_fold_request;      /* 切到循迹：强制收起龙门 */

/* ==========================================================================
 * 驱动接口
 * ========================================================================== */

/* 自动动作（阻塞到动作完成）*/
void Arm_Init(void);                 /* 设模式 + 下发初始位置 + 读回 */
void Arm_Gantry_Switch(int target);     /* 龙门移动到目标 P */
void Arm_Clamp_Switch(int target);      /* 夹爪移动到目标 P */

/* 手动摇杆（非阻塞，每 15ms 调一拍）*/
void Arm_RefreshStick(void);         /* 刷新本拍摇杆快照（只读一次）*/
void Arm_Gantry(void);               /* 左摇杆 前后 → 000 龙门 */
void Arm_Clamp(void);                /* 左摇杆 左右 → 002 夹爪 */
void Arm_Lift(void);                 /* 右摇杆 前后 → 001 升降 */

#endif /* COMP_SERVO_H */
