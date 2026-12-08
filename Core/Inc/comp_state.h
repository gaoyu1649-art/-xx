//
// Created by Lenovo on 2026/11/18.
//
#ifndef CARROTCUP_COMP_STATE_H
#define CARROTCUP_COMP_STATE_H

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
    three
} Motion_t;

typedef enum {
    phase0,
    phase1,
    phase2
}Phase_t;

typedef enum {
    Active,
    Stop,
    Done,
}System_t;

extern volatile gray_t state;
extern volatile Motion_t  motion;
extern volatile Phase_t phase;
extern volatile System_t system;

#endif //CARROTCUP_COMP_STATE_H
