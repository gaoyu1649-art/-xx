/**
  ******************************************************************************
  * @file    comp_servo.c
  * @brief   机械臂驱动层 —— 纯驱动，无权限判断
  ******************************************************************************
  *
  * 【对外接口】
  *
  *   初始化 / 自动动作（Servo_Control 用）
  *     Arm_Init()                     设模式 + 下发初始位置 + 读回
  *     Arm_Gantry_Switch(target)      按键：龙门 移动到 P
  *     Arm_Clamp_Switch(target)       按键：夹爪 移动到 P
  *
  *   摇杆手动控制（RC_Arm 每收到一帧调这三支，参数是那一帧的摇杆值）
  *     Arm_Gantry(raw)                左摇杆 前后 → 000 龙门
  *     Arm_Clamp (raw)                左摇杆 左右 → 002 夹爪
  *     Arm_Lift  (raw)                右摇杆 前后 → 001 升降
  *
  * 【三段式】
  *   摇杆值一律用 Remote_Control_AxisNorm() 归一化（和遥控底盘同一支函数）：
  *     死区 110 / 110~300 细调 / 300~600 中速 / 600~1000 快
  *   小幅推杆 → 每帧增量小 → 慢慢挪；满杆 → 每帧增量大 → 快速移动。
  *
  * 【舵机协议要点】
  *   #NNNPppppTtttt!   T 的单位随模式变化：
  *     角度模式 1~4 → T = 毫秒      000 龙门 / 002 夹爪
  *     定时模式 7/8 → T = 秒        001 升降
  *   ⚠️ 这是最容易踩的坑：同样是"1 秒"，角度轴要写 1000，定时轴写 1。
  ******************************************************************************
  */

#include "comp_servo.h"
#include "Remote_Control.h"      /* Remote_Control_AxisNorm */
#include "main.h"                /* HAL_GetTick */
#include "cmsis_os.h"
#include <math.h>

/* ==========================================================================
 * 舵机 / 机构参数表
 *
 *   这里是整台车舵机侧的"唯一参数来源"，改位置/速度/时长都在这。
 * ========================================================================== */

/* ---- 舵机本体配置：目前只用到 ID（模式/行程在 Arm_Init 的 boot[] 表里）---- */
const ServoPz g_servo_params[SERVO_AXIS_COUNT] = {
    [SERVO_CLAMP]  = { 2 },   /* 002 夹爪 */
    [SERVO_GANTRY] = { 0 },   /* 000 龙门 */
    [SERVO_LIFT]   = { 1 },   /* 001 升降 */
};

/* ---- 各动作的 P 值目标 ---- */
const int clamp_home_position   = 1500;   /* 夹爪回位兜底（读不到上电位置时用）*/
const int gantry_up_position    = 1500;   /* 龙门 放开 / 抬到顶 */
const int gantry_down_position  = 2500;   /* 龙门 收起（越深 P 越大，注意留余量防堵转）*/
const int clamp_open_position   = 1000;   /* 夹爪 放松 */
const int clamp_close_position  = 2200;   /* 夹爪 加紧 */
const int clamp_reset_position  = 1000;   /* 夹爪 上电复位位置（自检结束后停在这）*/

/* ---- 各轴的机械极限：P 值必须夹在这个范围内 ----
   ⚠️ 超出范围舵机会顶着机械止档持续堵转 → 抖动 / 过流 / 发热。
   角度轴（龙门/夹爪）才有效；升降是定时模式（P 是速度），hi<=lo 表示不设限。*/
static const struct { int lo, hi; } axis_limit[SERVO_AXIS_COUNT] = {
    [SERVO_GANTRY] = { 1500, 2500 },   /* 龙门：抬到顶 1500 ↔ 收到底 2500 */
    [SERVO_CLAMP]  = { 1000, 2200 },   /* 夹爪：复位 1000 ↔ 加紧 2200 */
    [SERVO_LIFT]   = {    0,    0 },   /* 升降：不设限 */
};

/* 把目标 P 夹进该轴的机械极限 */
static int LimitTarget(int axis, int p)
{
    if (axis < 0 || axis >= SERVO_AXIS_COUNT) return p;
    if (axis_limit[axis].hi <= axis_limit[axis].lo) return p;      /* 未设限 */

    if (p < axis_limit[axis].lo) return axis_limit[axis].lo;
    if (p > axis_limit[axis].hi) return axis_limit[axis].hi;
    return p;
}

/* ---- 时长参数（角度模式，单位毫秒）—— 分两条路径，别混 ---- */
const unsigned arm_step_ms         = 100;   /* 摇杆增量：每帧只挪几十 P，T 小 → 松手溜车少（滞后 ≈ 速度×T）*/
const unsigned arm_switch_ms       = 1000;  /* 按键整段：一次跳 1000~1200 P，T 给足才不会撞限位/半路读回 */
const unsigned arm_refresh_ms      = 80;    /* 自动动作发完帧后的间隔 */

/* ---- 升降（360° 定时模式：P 是速度，T 是【秒】）---- */
const unsigned lift_speed_p = 500;    /* 手动满杆：P1500±500 → P1000~P2000（协议定时模式满速）*/
const unsigned lift_frame_s = 1;      /* 发给舵机的 T：1 秒 */


/* ==========================================================================
 * 可调参数
 * ========================================================================== */

/* 机械臂专用增益：三段式曲线 × 这个值，上限仍 1.0。
   底盘走原始曲线（增益=1），所以改这里【不会影响底盘手感】。
   1.0 = 和底盘一样；2.0 = 快一倍；调大就是"推一点就走得多"。 */
#define ARM_NORM_GAIN    2.0f

#define ARM_STEP_P_MAX   40      /* 满杆每收到一帧加这么多 P。遥控 20Hz → 约 800 P/s */

/* ==========================================================================
 * 状态
 * ========================================================================== */

volatile Servo_t g_arm_state[SERVO_AXIS_COUNT];   /* 每轴的快照 */

/* ★ 舵机总线占用标志：
   Servo_Control 跑阻塞动作 / Arm_Init 期间置 1，期间 RC_Arm 的摇杆增量不发帧，
   避免和自检/按键动作的目标打架。 */
volatile bool servo_busy;

/* 动作请求（Remote_Control / 循迹状态机置位，Servo_Control 执行）*/
volatile bool arm_place_request;
volatile bool arm_toggle_gantry_request;
volatile bool arm_force_fold_request;
volatile bool arm_toggle_clamp_request;

static int     clamp_home_pos = -1;                /* 夹爪上电位置 */

/* 软件维护的目标 P（手动控制时不每帧读回，靠这个累加，才够平滑）*/
static int     axis_cmd[SERVO_AXIS_COUNT] = { 1500, 1600, 1600 };

/* 最近一次摇杆增量的时刻：读回校正只在"手已松开"时做，避免和手动控制打架 */
static volatile uint32_t last_stick_ms = 0;

/* ==========================================================================
 * 内部工具
 * ========================================================================== */

static int ReadNow(int axis)
{
    return Servo_ReadPosition(g_servo_params[axis].servo_id);
}

/* ==========================================================================
 * ① 上电初始化（严格按顺序，等上一步真的走完再做下一步）
 *
 *   ① 设工作模式
 *   ② 夹爪 → 1000（先松开，解除对龙门的机械干涉）
 *   ③ 龙门 → 1500
 *   ④ 升降 以 P1600 转 2 秒
 *   ⑤ 读回位置（诊断用）    ⑥ 放开摇杆控制
 *
 *   ⚠️ 每步之间用【固定延时】而不是"读位置等到位"：
 *      读位置可能提前返回（舵机报的是目标值而不是实际位置），
 *      结果是上一个轴还在动、下一个轴就发帧了 → 两个同时动。
 *   ⚠️ 必须串行：同时动作会把电源拉塌，舵机低压复位 → "一动一停"。
 *   ⚠️ 角度轴的 T 不能太长：实测 T=2000ms 会让舵机分段执行（一动一停），
 *      1000ms 才平滑。
 * ========================================================================== */

void Arm_Init(void)
{
    /* id / 模式（P 值在下面按顺序单独下发）*/
    static const struct { int id; int mode; } boot[SERVO_AXIS_COUNT] = {
        [SERVO_GANTRY] = { 0, 3 },   /* 000 龙门：180° 角度模式 */
        [SERVO_LIFT]   = { 1, 7 },   /* 001 升降：360° 定时模式  */
        [SERVO_CLAMP]  = { 2, 3 },   /* 002 夹爪：180° 角度模式 */
    };

    servo_busy     = true;      /* ★ 自检期间不让摇杆增量插进来 */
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

    /* ---- ① 设定工作模式 ---- */
    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        Servo_SetMode(boot[i].id, boot[i].mode);      /* #NNNPMODx! */
        DelayMs(20u);
        g_arm_state[i].mode = Servo_ReadMode(boot[i].id);
    }

    /* ---- ② 夹爪 → 1000 ----
       ★ 必须放在龙门之前：夹爪夹紧时它的保持力矩会抵住龙门机构，
         两边互顶 → 龙门和夹爪一起抖、"一卡一卡"。先松开就没有干涉。
       ★ 用固定延时（T + 300ms）而不是"读位置等到位"：
         读位置会提前返回（舵机可能报目标值而不是实际值），
         导致上一个轴还在动、下一个轴就发帧了 → 两个同时动。 */
    Servo_RawMove(g_servo_params[SERVO_CLAMP].servo_id,
                  clamp_reset_position, (int)arm_switch_ms);
    g_arm_state[SERVO_CLAMP].pos_target = clamp_reset_position;
    DelayMs(arm_switch_ms + 300u);

    /* ---- ③ 龙门 → 1500 ---- */
    Servo_RawMove(g_servo_params[SERVO_GANTRY].servo_id,
                  gantry_up_position, (int)arm_switch_ms);
    g_arm_state[SERVO_GANTRY].pos_target = gantry_up_position;
    DelayMs(arm_switch_ms + 300u);

    /* ---- ④ 升降：以 P1600 转 2 秒（定时模式，T 的单位是【秒】）---- */
    Servo_RawMove(g_servo_params[SERVO_LIFT].servo_id,
                  1600, (int)lift_frame_s * 2);
    DelayMs(2000u);

    /* ---- ⑤ 读回实际位置（只做诊断，不参与时序）---- */
    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        if (i == SERVO_LIFT) continue;          /* 定时模式没有绝对位置 */

        int z = ReadNow(i);
        g_arm_state[i].pos_now  = z;
        g_arm_state[i].pos_done = z;
        g_arm_state[i].status   = (z >= 0) ? SERVO_OK : SERVO_ERR_POSITION;
        if (z >= 0) axis_cmd[i] = z;
        if (i == SERVO_CLAMP && z >= 0) clamp_home_pos = z;
    }

    /* ---- ⑥ 确认上电完成 ---- */
    servo_busy = false;                        /* 放开摇杆控制 */
}

/* ==========================================================================
 * ② 自动动作：移动到目标 P（阻塞）
 * ========================================================================== */

static int Arm_MoveTo(int axis, int target)
{
    if (axis < 0 || axis >= SERVO_AXIS_COUNT) return SERVO_ERR_INIT;

    target = LimitTarget(axis, target);        /* ★ 目标先夹进机械极限 */

    int id   = g_servo_params[axis].servo_id;
    int from = ReadNow(axis);
    if (from < 0) from = g_arm_state[axis].pos_now;
    if (from < 0) from = target;

    int dur = (int)arm_switch_ms;              /* ★ 统一 1000ms，不做时间推算 */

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

/* ==========================================================================
 * ② 读回真实位置 + 极限校正（Servo_Control 空闲时周期性调用）
 *
 *   目的：
 *     1) 摇杆是"增量累加"，久了一定会漂（发帧丢、舵机没到位、机械顶住…）。
 *        定期用真实位置重设软件目标，把这个漂移吃掉。
 *     2) 把 P 值夹进机械极限：万一舵机被卡在限位外，下一次命令会把它拉回来。
 *
 *   ⚠️ 只在"手已松开 + 没有阻塞动作"时做：
 *      读位置是总线往返（慢则几十毫秒），和手动控制抢总线会让动作一顿一顿。
 * ========================================================================== */
void Arm_RefreshPosition(void)
{
    if (servo_busy) return;                                  /* 自动动作进行中 */
    if ((uint32_t)(HAL_GetTick() - last_stick_ms) < 300u) return;   /* 手还在推 */

    for (int i = 0; i < SERVO_AXIS_COUNT; i++) {
        if (i == SERVO_LIFT) continue;                       /* 定时模式没有绝对位置 */

        int z = ReadNow(i);
        if (z < 0) continue;                                 /* 读失败就跳过，不动目标 */

        g_arm_state[i].pos_now  = z;
        g_arm_state[i].pos_done = z;
        g_arm_state[i].status   = SERVO_OK;

        /* ★ 软件目标 = 真实位置，再夹进极限值 */
        axis_cmd[i]               = LimitTarget(i, z);
        g_arm_state[i].pos_target = axis_cmd[i];
    }
}

/* ==========================================================================
 * ③ 摇杆手动控制
 * ========================================================================== */

/* 机械臂专用摇杆归一化：在共享的三段式曲线上乘一个机械臂专属增益，再限幅到 ±1。 */
static float ArmAxisNorm(int16_t raw)
{
    float f = Remote_Control_AxisNorm(raw) * ARM_NORM_GAIN;
    if (f >  1.0f) return  1.0f;
    if (f < -1.0f) return -1.0f;
    return f;
}

/* 角度轴通用：摇杆归一化值 → 每帧增量 → 发一帧 */
static void AngleAxisStep(int axis, int16_t raw, int sign)
{
    if (servo_busy) return;                              /* 阻塞动作进行中，摇杆不插手 */

    float f = ArmAxisNorm((int16_t)(sign * (int)raw));   /* 三段式 × 机械臂增益 */
    if (f == 0.0f) return;                               /* 死区内不动 */

    int delta = (int)lroundf(f * (float)ARM_STEP_P_MAX);
    if (delta == 0) delta = (f > 0.0f) ? 1 : -1;         /* 小幅也至少动 1 */

    /* ★ 无软件限位：目标自由累加，实际行程交给舵机自己的模式/机械限位
       （只保证帧里 P 是 4 位数字，见 Servo_SendMoveFrame 的 0~9999 保护）*/
    axis_cmd[axis] += delta;
    axis_cmd[axis]  = LimitTarget(axis, axis_cmd[axis]);   /* ★ 夹进机械极限 */
    last_stick_ms   = HAL_GetTick();

    /* ★ 摇杆增量：T 固定 100ms（不按幅度推算），每帧只挪 delta 个 P，速度温和 */
    Servo_RawMove(g_servo_params[axis].servo_id, axis_cmd[axis], (int)arm_step_ms);

    g_arm_state[axis].pos_prev   = g_arm_state[axis].pos_now;
    g_arm_state[axis].pos_target = axis_cmd[axis];
    g_arm_state[axis].pos_now    = axis_cmd[axis];
    g_arm_state[axis].pos_done   = axis_cmd[axis];
    g_arm_state[axis].status     = SERVO_OK;
}

/**
 * @brief 龙门：左摇杆 前后（x），取反
 */
void Arm_Gantry(int16_t raw)
{
    AngleAxisStep(SERVO_GANTRY, raw, -1);
}

/**
 * @brief 夹爪：左摇杆 左右（w），取反
 */
void Arm_Clamp(int16_t raw)
{
    AngleAxisStep(SERVO_CLAMP, raw, -1);
}

/**
 * @brief 升降：右摇杆 前后（s），不取反
 * @note  定时模式，P 值就是速度：1500 = 停，1600 = +100，1800 = +300。
 *        每帧发一帧 T=1 秒，推住不放就是连续转；回中发 P1500 立刻停。
 */
void Arm_Lift(int16_t raw)
{
    if (servo_busy) return;

    float f = ArmAxisNorm(raw);                          /* 三段式 × 机械臂增益 */

    if (f == 0.0f) {
        Lift_Stop();                                     /* 回中 → 速度 0 */
        return;
    }

    int speed = (int)lroundf(f * (float)lift_speed_p);   /* ±500 */
    if (speed == 0) speed = (f > 0.0f) ? 1 : -1;

    Servo_RawMove(g_servo_params[SERVO_LIFT].servo_id,
                  1500 + speed,
                  (int)lift_frame_s);                    /* T = 1 秒 */
}
