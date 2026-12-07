#ifndef LEFT_LOOP_H
#define LEFT_LOOP_H

#include <stdint.h>

typedef enum {
    LOOP_APPROACH, LOOP_CROSS, LOOP_FOLLOW, LOOP_EXIT, LOOP_DONE, LOOP_HOLD
} LoopStage;

typedef struct {
    LoopStage stage;
    float entry_yaw, exit_yaw, progress;
    uint32_t since;
    unsigned stable;
    uint8_t tangent_seen, taking_arc;
    uint32_t tangent_ms;
} LeftLoop;

/* 普通循迹先给出速度；这里只在汇合点、圆的分支和出口接管。 */
void LeftLoop_Update(LeftLoop *loop, uint8_t gray, float yaw, uint32_t now,
                     float *vx, float *vy, float *omega);
#endif
