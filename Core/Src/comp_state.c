#include "comp_state.h"

volatile gray_t gray_state;
volatile Motion_t motion;
volatile Phase_t phase;
volatile System_t system;
volatile RC_t RC_state;
volatile Model_t model;
volatile uint8_t finish_locked = 0u;
volatile uint8_t vision_motion_new = 0u;
// Created by Lenovo on 2026/11/18.
//
