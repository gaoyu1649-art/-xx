#ifndef COMP_SERVO_H
#define COMP_SERVO_H

#include <stdbool.h>
#include "bsp_servo.h"

typedef struct {
    int servo_id;    /* 舵机 ID */
    int status;      /* SERVO_* 状态码 */
    int mode;        /* 读回来的工作模式 */
    int pos_now;     /* 当前位置（升降恒 -1，定时模式没有绝对位置）*/
    int pos_target;  /* 目标位置 */
    int pos_done;    /* 动作完成后的位置 */
    int pos_prev;    /* 上一拍位置 */
} Servo_t;

enum {
    SERVO_ERR_INIT,      /* 上电初始化未完成 / 轴号越界 */
    SERVO_ERR_POSITION,  /* 位置读取或下发失败 */
    SERVO_OK             /* 正常 */
};

extern const int clamp_home_position;       /* 夹爪回位兜底 1500 */
extern const int gantry_up_position;        /* 龙门 放开 1500 */
extern const int gantry_down_position;      /* 龙门 收起 2500 */
extern const int clamp_open_position;       /* 夹爪 放松 1000 */
extern const int clamp_close_position;      /* 夹爪 加紧 2200 */
extern const int clamp_reset_position;      /* 夹爪 上电复位 1000 */

extern const unsigned arm_step_ms;          /* 龙门/夹爪 摇杆增量：每帧 T=100ms */
extern const unsigned arm_switch_ms;          /* 龙门/夹爪 按键整段：T=1000ms */
extern const unsigned arm_refresh_ms;       /* 发完帧的间隔 */

extern volatile Servo_t g_arm_state[SERVO_AXIS_COUNT];   /* 三轴快照 */


/* 动作请求（Remote_Control 置位，Servo_Control 执行）*/
extern volatile bool arm_place_request;           /* 终点放物块：龙门抬起 + 夹爪松开 */
extern volatile bool arm_toggle_gantry_request;   /* K5 / bit2：龙门 收起 ⇄ 放开 */
extern volatile bool arm_toggle_clamp_request;    /* K4 / bit1：夹爪 加紧 ⇄ 放松 */
extern volatile bool arm_force_fold_request;      /* 切到循迹：强制收起龙门 */
extern volatile bool servo_busy;
extern volatile uint32_t arm_place_complete_count; /* “抬起+松开”读回均在目标±80P内才 +1 */

void Arm_Init(void);                 /* 设模式 + 下发初始位置 + 读回 */
bool Arm_Gantry_Switch(int target);     /* true=动作完成且读回在目标±80P内；失败/偏差过大 false */
bool Arm_Clamp_Switch(int target);      /* 同上，供按键/自动放物检查回执 */
void Arm_RefreshPosition(void);         /* 读回真实位置 + 把 P 夹进机械极限（空闲时调）*/
void Arm_Gantry(int16_t raw);        /* 左摇杆 前后 → 000 龙门 */
void Arm_Clamp (int16_t raw);        /* 左摇杆 左右 → 002 夹爪 */
void Arm_Lift  (int16_t raw);        /* 右摇杆 前后 → 001 升降 */

#endif /* COMP_SERVO_H */
