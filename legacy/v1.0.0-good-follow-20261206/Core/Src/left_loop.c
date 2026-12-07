#include "left_loop.h"

#define CROSS_SPEED 0.07f
#define EXIT_OFFSET_DEG 45.0f   /* 左下斜线来向与地图向上的夹角，首次试车估值。 */
#define LAP_GATE_DEG 315.0f

static float hold_heading(float yaw, float goal)
{
    /* 工程约定 yaw 增大表示左转，底盘 omega 增大表示右转。 */
    float cmd = (yaw - goal) * 0.045f;
    if (cmd > 1.2f) return 1.2f;
    if (cmd < -1.2f) return -1.2f;
    return cmd;
}

void LeftLoop_Update(LeftLoop *loop, uint8_t gray, float yaw, uint32_t now,
                     float *vx, float *vy, float *omega)
{
    /* 两组分开的黑线，或连续四、五路黑。 */
    unsigned run = gray;
    while (run && !(run & 1u)) run >>= 1;
    while (run & 1u) run >>= 1;
    int fork = run || gray == 0x1f || gray == 0x0f || gray == 0x1e;
    int centered = gray == 4 || gray == 6 || gray == 12;
    if (loop->stage == LOOP_APPROACH) {
        loop->stable = fork ? loop->stable + 1 : 0;
        if (loop->stable < 2) return;
        loop->stage = LOOP_CROSS;
        loop->entry_yaw = yaw;
        loop->exit_yaw = yaw + EXIT_OFFSET_DEG;
        loop->since = now;
        loop->stable = 0;
    }
    if (loop->stage == LOOP_FOLLOW) {
        loop->progress = yaw - loop->entry_yaw;  /* 不取模，保留整圈。 */
        float remaining = loop->exit_yaw + 360.0f - yaw;
        int near_exit = remaining >= -12.0f && remaining <= (fork ? 8.0f : 2.0f);
        int exit_seen = loop->progress >= LAP_GATE_DEG && near_exit && (fork || centered);
        loop->stable = exit_seen ? loop->stable + 1 : 0;
        if (loop->stable >= 2) {
            loop->stage = LOOP_EXIT;
            loop->since = now;
            loop->stable = 0;
        } else if (loop->progress > 470.0f || now - loop->since > 60000u) {
            loop->stage = LOOP_HOLD;
        } else {
            /* 第一次经过右侧切点，若同时看见圆弧和直线，沿左弧走。 */
            if (fork && !loop->tangent_seen && loop->progress > 15 && loop->progress < 75) {
                loop->exit_yaw = yaw;
                loop->tangent_ms = now;
                loop->tangent_seen = loop->taking_arc = 1;
            }
            if (loop->taking_arc && (yaw - loop->exit_yaw >= 12.0f ||
                                     now - loop->tangent_ms >= 250u || !gray))
                loop->taking_arc = 0;
            if ((fork && loop->progress < LAP_GATE_DEG) || loop->taking_arc) {
                *vx = CROSS_SPEED;
                *vy = 0;
                *omega = -1.2f;
            }
            return;
        }
    }
    if (loop->stage == LOOP_CROSS || loop->stage == LOOP_EXIT) {
        int exiting = loop->stage == LOOP_EXIT;
        uint32_t elapsed = now - loop->since;
        *vx = CROSS_SPEED;
        *vy = 0;
        *omega = hold_heading(yaw, exiting ? loop->exit_yaw + 360 : loop->entry_yaw);
        /* 离开宽黑后若只扫到一侧，就沿那条出线慢慢修方向。 */
        if (!exiting && !fork && gray && !centered) {
            if (gray & 3u) *omega = -0.8f;
            else if (gray & 24u) *omega = 0.8f;
        }
        loop->stable = elapsed >= (exiting ? 250u : 75u) && centered ? loop->stable + 1 : 0;
        if (loop->stable >= 4) {
            loop->stage = exiting ? LOOP_DONE : LOOP_FOLLOW;
            loop->since = now;
            loop->stable = 0;
        } else if (elapsed >= 1000u) {
            loop->stage = LOOP_HOLD;
        }
    }
    if (loop->stage == LOOP_HOLD) *vx = *vy = *omega = 0;
}
