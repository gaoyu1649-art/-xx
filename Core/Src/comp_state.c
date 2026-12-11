#include "comp_state.h"

volatile gray_t state;
volatile Motion_t motion;
volatile Phase_t phase;
volatile System_t system;
volatile bool track_done;   /* 1 = 循迹已完成（phase2 放物块后置位）*/
// Created by Lenovo on 2026/11/18.
//
