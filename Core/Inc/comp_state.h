//
// Created by Lenovo on 2026/11/18.
//
#ifndef CARROTCUP_COMP_STATE_H
#define CARROTCUP_COMP_STATE_H

#include <stdbool.h>

typedef enum {
    Middle,
    All_White,
    All_Black,
    Normal
} gray_t;

typedef enum {
    none,
    one,
    two,
    three,
    Stop
} Motion_t;

typedef enum {
    phase0,
    phase1,
    phase2
}Phase_t;

typedef enum {
    Active,
    Inactive,
    Chassis_Control,
    Arm_Control
} System_t;


extern volatile gray_t state;
extern volatile Motion_t  motion;
extern volatile Phase_t phase;
/* ==================== system 的语义（2026-12-11 重构）====================
   system 现在只表示【工作模式】，由遥控按键切换：
     Active           = 循迹
     Chassis_Control  = 遥控
     Arm_Control      = 机械臂
     Inactive         = 未激活（丢线 / 停用）
   ⚠️ 循迹的"运行态"用 track_done 表示，不再借用 system。
   ⚠️ Stop 现在属于 Motion_t（路口停止动作），不要再赋给 system。 */
extern volatile System_t system;

extern volatile bool track_done;   /* 1 = 循迹已完成（终点放置物块后置位）*/

#endif //CARROTCUP_COMP_STATE_H
