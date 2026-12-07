//
// Created by Lenovo on 2026/11/18.
//

#ifndef CARROTCUP_COMP_STATE_H
#define CARROTCUP_COMP_STATE_H

typedef enum {
    Middle,
    Stop,
    All_White,
    All_Black,
    Normal,
    Remote_Control
} Systemstate_t;

typedef enum {
    None,
    Right_Circle,
    Left_Circle,
    Left,
    Right,
    One,
    Two,
    Three,
    Red,
    Green,
    Yellow
} Motion_t;

typedef enum {
    phase0,
    phase1,
    phase2,
    phase3,
    phase4
}Phase_t;

extern volatile Systemstate_t state;
extern volatile Motion_t  motion;
extern volatile Phase_t phase;

#endif //CARROTCUP_COMP_STATE_H
