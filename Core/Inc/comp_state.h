//
// Created by Lenovo on 2026/11/18.
//
#ifndef CARROTCUP_COMP_STATE_H
#define CARROTCUP_COMP_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    Middle,
    All_White,
    All_Black,
    Normal
} gray_t;

typedef enum {
    None,
    Left,
    Straight,
    Right,
    Stop,
    Red_Stop,
    Turn_around,
    Backward,
} Motion_t;

typedef enum {
    phase0,
    phase1,
    phase2
}Phase_t;

typedef enum {
    Active,
    Inactive,
} System_t;

typedef enum {
    Chassis_Control,
    Arm_Control,
    Gray_Scale
}Model_t;

typedef enum {
    connected,
    disconnected,
}RC_t;

extern volatile gray_t   gray_state;
extern volatile Motion_t motion;
extern volatile Phase_t  phase;
extern volatile System_t system;
extern volatile RC_t     RC_state;
extern volatile Model_t  model;
extern volatile uint8_t  finish_locked;      /* 1 = 已进入终点掉头/倒车/放物块，禁止视觉与环岛打断 */
extern volatile uint8_t  vision_motion_new;  /* 1 = 视觉刚下发新的路口动作，需重置 motion_cnt */

#endif //CARROTCUP_COMP_STATE_H
