#ifndef SQUARE_TRACK_H
#define SQUARE_TRACK_H
#include <stdint.h>

typedef enum { SQUARE_FOLLOW, SQUARE_TURN, SQUARE_LOST } SquareStage;

typedef struct {
    SquareStage stage;
    int side, candidate;
    unsigned samples, centered;
    uint32_t side_ms, start_ms, ambiguous_ms;
    int ambiguous;
    float yaw_at_turn, omega;
} SquareTrack;

void Square_Update(SquareTrack *t, unsigned gray, float yaw, uint32_t now,
                   float *vx, float *vy, float *omega);
#endif
