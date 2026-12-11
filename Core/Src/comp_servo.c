/**
  ******************************************************************************
  * @file    comp_servo.c
  * @brief   机械臂驱动层 —— 纯驱动，无权限判断
  ******************************************************************************
  *
  * 【对外接口】
  *
  *   初始化 / 自动动作（Servo_Control 用）
  *     Arm_Init()                     设模式 + 下发初始位置
  *     Arm_MoveTo(axis, target)       角度轴移动到目标 P（阻塞）
  *     Arm_MoveGantry(target)         龙门
  *     Arm_MoveClamp(target)          夹爪
  *     Arm_LiftRun(dir, seconds)      升降跑 N 秒
  *     Arm_LiftStop()                 升降停
  *     Arm_HomeAll()                  回位
  *
  *   摇杆手动控制（Arm_Task 每拍调这三支）
  *     Arm_RefreshStick()             刷新本拍摇杆快照
  *     Arm_Gantry()                   左摇杆 前后 → 龙门
  *     Arm_Clamp()                    左摇杆 左右 → 夹爪
  *     Arm_Lift()                     右摇杆 前后 → 升降
  *
  * 【三段式】
  *   摇杆值一律用 Remote_Control_AxisNorm() 归一化（和遥控底盘同一支函数）：
  *     死区 110 / 110~300 细调 / 300~600 中速 / 600~1000 快
  *   小幅推杆 → 每拍增量小 → 慢慢挪；满杆 → 每拍增量大 → 快速移动。
  *
  * 【舵机协议要点】
  *   #NNNPppppTtttt!   T 的单位随模式变化：
  *     角度模式 1~4 → T = 毫秒      000 龙门 / 002 夹爪
  *     定时模式 7/8 → T = 秒        001 升降
  ******************************************************************************
  */

#include "comp_servo.h"
#include "Remote_Control.h"      /* Remote_Control_AxisNorm */
#include "cmsis_os.h"
#include <math.h>

/* ==========================================================================
 * 舵机 / 机构参数表（原 pz.c，2026-12-11 并入本文件）
 *
 *   这里是整台车舵机侧的"唯一参数来源"，改位置/速度/时长都在这。
 *   外部文件通过 comp_servo.h 使用，不需要知道这些常量的定义在哪。
 * ========================================================================== */

/* ---- 舵机本体配置：ID / 模式(0=上电再读) / P 下限 / P 上限 / 手动步进角度 ---- */
const ServoPz g_servo_params[SERVO_AXIS_COUNT] = {
    [SERVO_CLAMP]  = { 2, 0, 1000, 2200, 10 },   /* 002 夹爪 */
    [SERVO_GANTRY] = { 0, 0, 1500, 2500,  8 },   /* 000 龙门 */
    [SERVO_LIFT]   = { 1, 0,    0,    0,  0 },   /* 001 升降（360°定时，P 无行程概念）*/
};

/* ---- 各动作的 P 值目标 ---- */
const int clamp_home_position   = 1500;   /* 夹爪回位兜底（读不到上电位置时用）*/
const int gantry_up_position    = 1500;   /* 龙门 放开 / 抬到顶 */
const int gantry_down_position  = 2500;   /* 龙门 收起（越深 P 越大，注意留余量防堵转）*/
const int clamp_open_position   = 1000;   /* 夹爪 放松 */
const int clamp_close_position  = 2200;   /* 夹爪 加紧 */
const int clamp_release_position= 1000;   /* 夹爪 放物块松开位 */

/* ---- 时长参数 ---- */
const unsigned gantry_ms_per_100_p = 150;  /* 角度轴每 100 P 给多少 ms */
const unsigned arm_refresh_ms      = 80;   /* 自动动作发完帧后的间隔 */

/* ---- 升降（360° 定时模式：P 是速度，T 是【秒】）---- */
const unsigned lift_speed_p = 500;    /* 手动满杆：P1500±500 → P1000~P2000（协议定时模式满速）*/
const unsigned lift_frame_s = 1;      /* 发给舵机的 T：1 秒 */
const unsigned lift_frame_ms = 1000;  /* 对应毫秒，本地 Delay 用 */


/* ==========================================================================
 * 可调参数
 * ========================================================================== */

/* 机械臂专用增益：三段式曲线 × 这个值，上限仍 1.0。
   底盘走原始曲线（增益=1），所以改这里【不会影响底盘手感】。
   1.0 = 和底盘一样；2.0 = 快一倍；调大就是"推一点就走得多"。 */
#define ARM_NORM_GAIN    2.0f

#define ARM_STEP_P_MAX   40      /* 满杆每拍的目标增量（P 值）。15ms 一拍 → 约 2600 P/s */
#define ARM_MOVE_MIN_MS  40      /* 每帧最短 T，太短舵机会顿 */
#define ARM_MOVE_STEP_MS 40      /* 增量越大给的 T 越长 */

/* ==========================================================================
 * 状态
 * ========================================================================== */

volatile ServoJg g_arm_state[SERVO_AXIS_COUNT];   /* 每轴的快照 */


/* 动作请求（Remote_Control / 循迹状态机置位，Servo_Control 执行）*/
volatile bool arm_place_request;
volatile bool arm_toggle_gantry_request;
volatile bool arm_force_fold_request;
volatile bool arm_toggle_clamp_request;

static bool    arm_ready;                          /* Arm_Init 是否跑完 */
static int     clamp_home_pos = -1;                /* 夹爪上电位置 */

static RcStick arm_stick;                          /* 本拍摇杆快照 */

/* 软件维护的目标 P（手动控制时不每拍读回，靠这个累加，才够平滑）*/
static int     axis_cmd[SERVO_AXIS_COUNT] = { 1500, 1600, 1600 };

/* ==========================================================================
 * 内部工具
 * ========================================================================== */

/* P 差值 → 角度模式的持续时长（ms）*/
static int MoveDurationMs(int from, int to)
{
    int d = (to > from) ? (to - from) : (from - to);
    return 250 + d * (int)gantry_ms_per_100_p / 100;
}

static int ReadNow(int axis)
{
    return Servo_ReadPosition(g_servo_params[axis].servo_id);
}

/* ==========================================================================
 * ① 上电初始化：设定工作模式 + 下发初始位置
 * ========================================================================== */

void Arm_Init(void)
{
    /* id / 模式 / 初始 P / T 值（角度模式 ms，定时模式秒）*/
    static const struct { int id; int mode; int pulse; int duration; } boot[SERVO_AXIS_COUNT] = {
        [SERVO_GANTRY] = { 0, 3, 1500, 2 },   /* #000P1500T0002! 180°顺时针 */
        [SERVO_LIFT]   = { 1, 7, 1600, 2 },   /* #001P1600T0002! 定时顺时针，2 秒 */
        [SERVO_CLAMP]  = { 2, 3, 1600, 2 },   /* #002P1600T0002! 180°顺时针 */
    };

    arm_ready      = false;
    clamp_home_pos = -1;

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        g_arm_state[i] = (ServoJg){
            .servo_id   = g_servo_params[i].servo_id,
            .status     = SERVO_ERR_INIT,
            .mode       = -1,
            .pos_now    = -1,
            .pos_target = -1,
            .pos_done   = -1,
            .pos_prev   = -1,
        };
        axis_cmd[i] = boot[i].pulse;          /* 软件目标值对齐上电位置 */
    }

    /* ---- ① 设定工作模式 ---- */
    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        Servo_SetMode(boot[i].id, boot[i].mode);      /* #NNNPMODx! */
        DelayMs(20u);
        g_arm_state[i].mode = Servo_ReadMode(boot[i].id);
    }

    /* ---- ② 下发初始位置 ---- */
    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        Servo_RawMove(boot[i].id, boot[i].pulse, boot[i].duration);
        g_arm_state[i].pos_target = boot[i].pulse;
    }

    DelayMs(2100u);                            /* 等升降把定时那 2 秒跑完 */

    /* ---- ③ 读回位置（升降没有绝对位置，跳过）---- */
    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        if (i == SERVO_LIFT) continue;

        int z = ReadNow(i);
        g_arm_state[i].pos_now  = z;
        g_arm_state[i].pos_done = z;
        g_arm_state[i].status   = (z >= 0) ? SERVO_OK : SERVO_ERR_POSITION;
        if (z >= 0) axis_cmd[i] = z;           /* 用真实位置校准软件目标 */

        if (i == SERVO_CLAMP && z >= 0) clamp_home_pos = z;
    }

    arm_ready = true;
}

static int Arm_MoveTo(int axis, int target)
{
    if (axis < 0 || axis >= SERVO_AXIS_COUNT) return SERVO_ERR_INIT;

    int id   = g_servo_params[axis].servo_id;
    int from = ReadNow(axis);
    if (from < 0) from = g_arm_state[axis].pos_now;
    if (from < 0) from = target;

    int dur = MoveDurationMs(from, target);

    Servo_RawMove(id, target, dur);
    DelayMs((unsigned)dur + 200u);

    int done = ReadNow(axis);

    axis_cmd[axis]               = (done >= 0) ? done : target;
    g_arm_state[axis].pos_prev   = from;
    g_arm_state[axis].pos_target = target;
    g_arm_state[axis].pos_done   = done;
    g_arm_state[axis].pos_now    = axis_cmd[axis];
    g_arm_state[axis].status     = (done >= 0) ? SERVO_OK : SERVO_ERR_POSITION;

    DelayMs((unsigned)arm_refresh_ms);

    return g_arm_state[axis].status;
}

void Arm_Gantry_Switch(int target) { (void)Arm_MoveTo(SERVO_GANTRY, target); }
void Arm_Clamp_Switch (int target) { (void)Arm_MoveTo(SERVO_CLAMP,  target); }

/* ==================== 刷新本拍摇杆快照 ====================
   每拍只读一次，三支轴函数共用，避免重复进临界区。 */
void Arm_RefreshStick(void)
{
    arm_stick = Radio_Read().stick;
}

/* ==================== 机械臂专用摇杆归一化 ====================
   在共享的三段式曲线上乘一个机械臂专属增益，再限幅到 ±1。
   底盘用的是原函数（增益=1），所以调整这里不会动到底盘。 */
static float ArmAxisNorm(int16_t raw)
{
    float f = Remote_Control_AxisNorm(raw) * ARM_NORM_GAIN;
    if (f >  1.0f) return  1.0f;
    if (f < -1.0f) return -1.0f;
    return f;
}

/* 角度轴通用：摇杆归一化值 → 每拍增量 → 发一帧 */
static void AngleAxisStep(int axis, int16_t raw, int sign)
{
    float f = ArmAxisNorm((int16_t)(sign * (int)raw));   /* 三段式 × 机械臂增益 */
    if (f == 0.0f) return;                                           /* 死区内不动 */

    int delta = (int)lroundf(f * (float)ARM_STEP_P_MAX);
    if (delta == 0) delta = (f > 0.0f) ? 1 : -1;                     /* 小幅也至少动 1 */

    /* ★ 无软件限位：目标自由累加，实际行程交给舵机自己的模式/机械限位
       （只保证帧里 P 是 4 位数字，见 Servo_SendMoveFrame 的 0~9999 保护）*/
    axis_cmd[axis] += delta;

    /* 增量越大，给的 T 越长，舵机才跟得上 */
    unsigned dur = ARM_MOVE_MIN_MS + (unsigned)(lroundf(fabsf(f) * ARM_MOVE_STEP_MS));

    Servo_RawMove(g_servo_params[axis].servo_id, axis_cmd[axis], (int)dur);

    g_arm_state[axis].pos_prev   = g_arm_state[axis].pos_now;
    g_arm_state[axis].pos_target = axis_cmd[axis];
    g_arm_state[axis].pos_now    = axis_cmd[axis];
    g_arm_state[axis].pos_done   = axis_cmd[axis];
    g_arm_state[axis].status     = SERVO_OK;
}

/**
 * @brief 龙门：左摇杆 前后（x），取反
 * @note  15ms 一拍；满杆每拍 40 P，约 2600 P/s，1500→2450 约 0.37 秒
 */
void Arm_Gantry(void)
{
    AngleAxisStep(SERVO_GANTRY, arm_stick.x, -1);
}

/**
 * @brief 夹爪：左摇杆 左右（w），取反
 */
void Arm_Clamp(void)
{
    AngleAxisStep(SERVO_CLAMP, arm_stick.w, -1);
}

/**
 * @brief 升降：右摇杆 前后（s），不取反
 * @note  定时模式，P 值就是速度：1500 = 停，1600 = +100，1800 = +300。
 *        每拍发一帧 T=1 秒，推住不放就是连续转；回中发 P1500 立刻停。
 */
void Arm_Lift(void)
{
    float f = ArmAxisNorm(arm_stick.s);                  /* 三段式 × 机械臂增益 */

    if (f == 0.0f) {
        Lift_Stop();                                    /* 回中 → 速度 0 */
        return;
    }

    int speed = (int)lroundf(f * (float)lift_speed_p);   /* ±500 */
    if (speed == 0) speed = (f > 0.0f) ? 1 : -1;

    Servo_RawMove(g_servo_params[SERVO_LIFT].servo_id,
                  1500 + speed,
                  (int)lift_frame_s);                   /* T = 1 秒 */
}
