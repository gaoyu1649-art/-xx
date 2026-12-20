/* 角度模式的 T 单位为毫秒，升降定时模式的 T 单位为秒。 */

#include "comp_servo.h"
#include "Remote_Control.h"      /* Remote_Control_AxisNorm */
#include "main.h"                /* HAL_GetTick */
#include "cmsis_os.h"
#include <math.h>

#define ARM_POSITION_TOLERANCE_P 80   /* 目标P与读回P允许误差；异常大偏差不报“已到位” */

/* ==========================================================================
 * 舵机 / 机构参数表
 * ========================================================================== */
const ServoPz g_servo_params[SERVO_AXIS_COUNT] = {
    [SERVO_CLAMP]  = { 2 },   /* 002 夹爪 */
    [SERVO_GANTRY] = { 0 },   /* 000 龙门 */
    [SERVO_LIFT]   = { 1 },   /* 001 升降 */
};

const int clamp_home_position   = 1500;   /* 夹爪回位兜底（读不到上电位置时用）*/
const int gantry_up_position    = 1500;   /* 龙门 放开 / 抬到顶 */
const int gantry_down_position  = 2500;   /* 龙门 收起（越深 P 越大，注意留余量防堵转）*/
const int clamp_open_position   = 1000;   /* 夹爪 放松 */
const int clamp_close_position  = 2200;   /* 夹爪 加紧 */
const int clamp_reset_position  = 1000;   /* 夹爪 上电复位位置（自检结束后停在这）*/

static const struct { int lo, hi; } axis_limit[SERVO_AXIS_COUNT] = {
    [SERVO_GANTRY] = { 1500, 2500 },
    [SERVO_CLAMP]  = { 1000, 2200 },
    [SERVO_LIFT]   = {    0,    0 },
};

static int LimitTarget(int axis, int p)
{
    if (axis < 0 || axis >= SERVO_AXIS_COUNT) return p;
    if (axis_limit[axis].hi <= axis_limit[axis].lo) return p;

    if (p < axis_limit[axis].lo) return axis_limit[axis].lo;
    if (p > axis_limit[axis].hi) return axis_limit[axis].hi;
    return p;
}

const unsigned arm_step_ms         = 100;
const unsigned arm_switch_ms       = 1000;
const unsigned arm_refresh_ms      = 80;

const unsigned lift_speed_p = 500;
const unsigned lift_frame_s = 1;

#define ARM_NORM_GAIN    2.0f
#define ARM_STEP_P_MAX   40

volatile Servo_t g_arm_state[SERVO_AXIS_COUNT];

volatile bool servo_busy;

volatile bool arm_place_request;
volatile bool arm_toggle_gantry_request;
volatile bool arm_force_fold_request;
volatile bool arm_toggle_clamp_request;
volatile uint32_t arm_place_complete_count;

static int     clamp_home_pos = -1;

static int     axis_cmd[SERVO_AXIS_COUNT] = { 1500, 1600, 1600 };

static volatile uint32_t last_stick_ms = 0;
static volatile uint32_t manual_cmd_seq = 0;

static int ReadNow(int axis)
{
    return Servo_ReadPosition(g_servo_params[axis].servo_id);
}

void Arm_Init(void)
{
    static const struct { int id; int mode; } boot[SERVO_AXIS_COUNT] = {
        [SERVO_GANTRY] = { 0, 3 },
        [SERVO_LIFT]   = { 1, 7 },
        [SERVO_CLAMP]  = { 2, 3 },
    };

    servo_busy     = true;
    clamp_home_pos = -1;

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        g_arm_state[i] = (Servo_t){
            .servo_id   = g_servo_params[i].servo_id,
            .status     = SERVO_ERR_INIT,
            .mode       = -1,
            .pos_now    = -1,
            .pos_target = -1,
            .pos_done   = -1,
            .pos_prev   = -1,
        };
    }
    axis_cmd[SERVO_GANTRY] = gantry_up_position;
    axis_cmd[SERVO_LIFT]   = 1600;
    axis_cmd[SERVO_CLAMP]  = clamp_reset_position;

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        Servo_SetMode(boot[i].id, boot[i].mode);
        DelayMs(20u);
        g_arm_state[i].mode = Servo_ReadMode(boot[i].id);
    }

    Servo_RawMove(g_servo_params[SERVO_CLAMP].servo_id,
                  clamp_reset_position, (int)arm_switch_ms);
    g_arm_state[SERVO_CLAMP].pos_target = clamp_reset_position;
    DelayMs(arm_switch_ms + 300u);

    Servo_RawMove(g_servo_params[SERVO_GANTRY].servo_id,
                  gantry_up_position, (int)arm_switch_ms);
    g_arm_state[SERVO_GANTRY].pos_target = gantry_up_position;
    DelayMs(arm_switch_ms + 300u);

    Servo_RawMove(g_servo_params[SERVO_LIFT].servo_id,
                  1600, (int)lift_frame_s * 2);
    DelayMs(2000u);

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        if (i == SERVO_LIFT) continue;

        int z = ReadNow(i);
        g_arm_state[i].pos_now  = z;
        g_arm_state[i].pos_done = z;
        g_arm_state[i].status   = (z >= 0) ? SERVO_OK : SERVO_ERR_POSITION;
        if (z >= 0) axis_cmd[i] = z;
        if (i == SERVO_CLAMP && z >= 0) clamp_home_pos = z;
    }

    servo_busy = false;
}

static bool Arm_MoveTo(int axis, int target)
{
    if (axis < 0 || axis >= SERVO_AXIS_COUNT) return false;

    target = LimitTarget(axis, target);

    int id   = g_servo_params[axis].servo_id;
    int from = ReadNow(axis);
    if (axis == SERVO_GANTRY && target == gantry_down_position &&
        from == target && g_arm_state[axis].pos_done == target &&
        g_arm_state[axis].status == SERVO_OK &&
        (uint32_t)(HAL_GetTick() - last_stick_ms) >= 300u) {
        return true;
    }
    if (from < 0) from = g_arm_state[axis].pos_now;
    if (from < 0) from = target;

    int dur = (int)arm_switch_ms;

    if (!Servo_RawMove(id, target, dur)) {
        g_arm_state[axis].status = SERVO_ERR_POSITION;
        return false;
    }
    DelayMs((unsigned)dur + 200u);

    int done = ReadNow(axis);
    int diff = done - target;
    if (diff < 0) diff = -diff;
    if (done < 0 || diff > ARM_POSITION_TOLERANCE_P) {
        DelayMs((unsigned)arm_refresh_ms);
        done = ReadNow(axis);
        diff = done - target;
        if (diff < 0) diff = -diff;
    }
    const bool reached = (done >= 0 && diff <= ARM_POSITION_TOLERANCE_P);

    axis_cmd[axis]               = (done >= 0) ? done : target;
    g_arm_state[axis].pos_prev   = from;
    g_arm_state[axis].pos_target = target;
    g_arm_state[axis].pos_done   = done;
    g_arm_state[axis].pos_now    = axis_cmd[axis];
    g_arm_state[axis].status     = reached ? SERVO_OK : SERVO_ERR_POSITION;

    DelayMs((unsigned)arm_refresh_ms);

    return reached;
}

bool Arm_Gantry_Switch(int target) { return Arm_MoveTo(SERVO_GANTRY, target); }
bool Arm_Clamp_Switch (int target) { return Arm_MoveTo(SERVO_CLAMP, target); }

void Arm_RefreshPosition(void)
{
    if (servo_busy) return;
    if ((uint32_t)(HAL_GetTick() - last_stick_ms) < 300u) return;
    const uint32_t seq = manual_cmd_seq;

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        if (i == SERVO_LIFT) continue;

        int z = ReadNow(i);
        if (z < 0) continue;
        if (manual_cmd_seq != seq) return;

        g_arm_state[i].pos_now  = z;
        g_arm_state[i].pos_done = z;
        g_arm_state[i].status   = SERVO_OK;

        axis_cmd[i]               = LimitTarget(i, z);
        g_arm_state[i].pos_target = axis_cmd[i];
    }
}

static float ArmAxisNorm(int16_t raw)
{
    float f = Remote_Control_AxisNorm(raw) * ARM_NORM_GAIN;
    if (f >  1.0f) return  1.0f;
    if (f < -1.0f) return -1.0f;
    return f;
}

static void AngleAxisStep(int axis, int16_t raw, int sign)
{
    if (servo_busy) return;

    float f = ArmAxisNorm((int16_t)(sign * (int)raw));
    if (f == 0.0f) return;

    int delta = (int)lroundf(f * (float)ARM_STEP_P_MAX);
    if (delta == 0) delta = (f > 0.0f) ? 1 : -1;

    axis_cmd[axis] += delta;
    axis_cmd[axis]  = LimitTarget(axis, axis_cmd[axis]);
    manual_cmd_seq++;
    last_stick_ms   = HAL_GetTick();

    Servo_RawMove(g_servo_params[axis].servo_id, axis_cmd[axis], (int)arm_step_ms);

    g_arm_state[axis].pos_prev   = g_arm_state[axis].pos_now;
    g_arm_state[axis].pos_target = axis_cmd[axis];
    g_arm_state[axis].pos_now    = axis_cmd[axis];
    g_arm_state[axis].pos_done   = axis_cmd[axis];
    g_arm_state[axis].status     = SERVO_OK;
}

void Arm_Gantry(int16_t raw)
{
    AngleAxisStep(SERVO_GANTRY, raw, -1);
}

void Arm_Clamp(int16_t raw)
{
    AngleAxisStep(SERVO_CLAMP, raw, -1);
}

void Arm_Lift(int16_t raw)
{
    if (servo_busy) return;

    float f = ArmAxisNorm(raw);

    if (f == 0.0f) {
        Lift_Stop();
        return;
    }

    int speed = (int)lroundf(f * (float)lift_speed_p);
    if (speed == 0) speed = (f > 0.0f) ? 1 : -1;

    Servo_RawMove(g_servo_params[SERVO_LIFT].servo_id,
                  1500 + speed,
                  (int)lift_frame_s);
}
