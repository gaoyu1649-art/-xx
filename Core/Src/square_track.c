#include "square_track.h"
#include <math.h>

static float approach(float current, float target)
{
    float delta = target - current;
    if (delta > 0.12f) delta = 0.12f;
    if (delta < -0.12f) delta = -0.12f;
    return current + delta;
}

void Square_Update(SquareTrack *t, unsigned gray, float yaw, uint32_t now,
                   float *vx, float *vy, float *omega)
{
    const int center = gray == 4 || gray == 6 || gray == 12;
    const int left = !!(gray & 1) * 3 + !!(gray & 2);
    const int right = !!(gray & 16) * 3 + !!(gray & 8);
    const int diff = right - left;
    const int side = (diff > 0) - (diff < 0);
    const int ambiguous = gray == 0 || gray == 31;
    float target = 0;
    *vx = *vy = 0;

    if (t->stage == SQUARE_FOLLOW) {
        if (!ambiguous && (diff >= 2 || diff <= -2)) {
            t->side = side;
            t->side_ms = now;
        }
        int corner = (diff >= 3 || diff <= -3) ? side : 0;
        if (corner && corner == t->candidate) {
            if (t->samples < 2) t->samples++;
        } else {
            t->candidate = corner;
            t->samples = corner != 0;
        }
        if (ambiguous && !t->ambiguous) t->ambiguous_ms = now;
        t->ambiguous = ambiguous;
        int recent = t->side && now - t->side_ms <= 180u;
        if (t->samples >= 2 || (ambiguous && recent)) {
            t->stage = SQUARE_TURN;
            t->yaw_at_turn = yaw;
            t->start_ms = now;
            t->centered = 0;
        } else if (ambiguous && now - t->ambiguous_ms >= 100u) {
            t->stage = SQUARE_LOST;
            t->centered = 0;
        } else {
            unsigned count = 0;
            for (unsigned bits = gray; bits; bits >>= 1) count += bits & 1u;
            target = count ? 0.60f * diff / count : 0.0f;
            *vx = ambiguous ? 0.035f : (center ? 0.085f : 0.055f);
            *vy = t->omega * 0.012f;
        }
    }
    if (t->stage == SQUARE_TURN) {
        float turned = fabsf(yaw - t->yaw_at_turn);
        *vx = (gray && gray != 31 && turned < 55.0f) ? 0.025f : 0.0f;
        *vy = 0;
        target = t->side * (turned < 65.0f ? 1.35f : 0.85f);
        if (center && turned >= 20.0f) {
            target = 0;
            if (++t->centered >= 3) {
                t->stage = SQUARE_FOLLOW;
                t->side = t->samples = t->ambiguous = 0;
            }
        } else {
            t->centered = 0;
        }
        if (t->stage == SQUARE_TURN && (turned >= 110.0f || now - t->start_ms >= 1800u)) {
            t->stage = SQUARE_LOST;
            t->centered = 0;
        }
    }
    if (t->stage == SQUARE_LOST) {
        *vx = *vy = target = t->omega = 0;
        t->centered = center ? t->centered + 1 : 0;
        if (t->centered >= 3) *t = (SquareTrack){0};
    }
    t->omega = approach(t->omega, target);
    *omega = t->omega;
}
