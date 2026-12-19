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
    FIELD_BLUE,
    FIELD_RED
} TrackField_t;

extern volatile gray_t   gray_state;
extern volatile Motion_t motion;
extern volatile Phase_t  phase;
extern volatile System_t system;
extern volatile Model_t  model;
extern volatile TrackField_t track_field;  /* 进入循迹时选择场地，只影响首次路口 1/3 道 */
extern volatile uint8_t  finish_locked;      /* 1 = 已进入终点掉头/倒车/放物块，禁止视觉与环岛打断 */

#endif //CARROTCUP_COMP_STATE_H
