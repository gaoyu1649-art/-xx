#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "Remote_Control.h"
#include "usart_user.h"
#include "comp_state.h"
#include "comp_servo.h"
#include "comp_chassis.h"
#include "comp_PID.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "cmsis_os.h"

volatile Remote_Status g_rc_status;
volatile float rc_cmd_vx    = 0.0f;
volatile float rc_cmd_vy    = 0.0f;
volatile float rc_cmd_omega = 0.0f;

/* 上一帧按键（边沿检测：只有"新按下"才触发动作）*/
static uint8_t previous_keys;

/* 最近一次收到【有效摇杆帧】的时刻，防止仅剩心跳/非法摇杆帧时底盘保持旧速度 */
static uint32_t last_stick_ok_ms;
static bool     stick_timed_out;

/* 本拍帧快照：在临界区里从 RC_message 整帧拷一份，之后所有解析都读这份 */
static uint8_t rc_snap[RC_FRAME_MAX];

/* ==========================================================================
 * 小工具
 * ========================================================================== */

static int16_t rc_le16(const uint8_t *b)
{
    int32_t v = b[0] + (int32_t)b[1] * 256;
    if (v >= 32768) v -= 65536;
    return (int16_t)v;
}

static bool rc_axis_valid(int16_t a)
{
    return a >= RC_AXIS_MIN && a <= RC_AXIS_MAX;
}

/* 清零底盘目标速度与解算输入（切模式 / 丢线时调用，防止继承旧速度）*/
static void rc_clear_chassis_cmd(void)
{
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4u; i++) target_rpm[i] = 0.0f;
    rc_cmd_vx    = 0.0f;
    rc_cmd_vy    = 0.0f;
    rc_cmd_omega = 0.0f;
    vx    = 0.0f;
    vy    = 0.0f;
    omega = 0.0f;
    taskEXIT_CRITICAL();
}

/* 丢线时把所有执行机构停住：
   底盘 target_rpm = 0；升降发 P1500（定时模式不主动叫停会一直转）。*/
static void rc_stop_all(void)
{
    rc_clear_chassis_cmd();
    (void)Lift_Stop();
}

/* 解包摇杆帧 DATA（8 字节 = 4 个 int16 LE）。
   任一轴越界 → 整帧作废（防止错位半帧被当成有效数据）。*/
static bool rc_unpack_stick(int16_t *x, int16_t *y, int16_t *w, int16_t *s)
{
    const uint8_t *d = rc_snap + 4;

    int16_t ax = rc_le16(d + 0);
    int16_t ay = rc_le16(d + 2);
    int16_t aw = rc_le16(d + 4);
    int16_t as = rc_le16(d + 6);

    if (!rc_axis_valid(ax) || !rc_axis_valid(ay) ||
        !rc_axis_valid(aw) || !rc_axis_valid(as)) {
        g_rc_status.errors++;
        return false;
    }

    g_rc_status.stick.x = ax;
    g_rc_status.stick.y = ay;
    g_rc_status.stick.w = aw;
    g_rc_status.stick.s = as;
    g_rc_status.frames++;

    last_stick_ok_ms = HAL_GetTick();
    stick_timed_out  = false;

    *x = ax; *y = ay; *w = aw; *s = as;
    return true;
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */

void Remote_Control_Start(void)
{
    memset((void *)&g_rc_status, 0, sizeof g_rc_status);
    previous_keys    = 0u;
    last_stick_ok_ms = 0u;
    stick_timed_out  = false;

    /* 上电默认：遥控模式 + 使能
       model  = 控制模式（Chassis_Control / Arm_Control / Gray_Scale）
       system = 使能（Active）/ 失能（Inactive）*/
    model      = Chassis_Control;
    system     = Active;

    USART_User_Start();      /* 启动 UART5 单字节中断接收 */
}

/* ==========================================================================
 * 主入口
 * ========================================================================== */

void RC_Judge(void)
{
    uint32_t now = HAL_GetTick();

    /* ---- 1) 链路超时：每拍都查，不依赖有没有新帧 ---- */
    if (g_rc_status.connected &&
        (uint32_t)(now - g_rc_status.last_frame_ms) >= RC_LINK_TIMEOUT_MS) {

        g_rc_status.connected = false;
        memset((void *)&g_rc_status.stick, 0, sizeof g_rc_status.stick);
        previous_keys    = 0u;
        last_stick_ok_ms = 0u;
        stick_timed_out  = true;

        /* ★ 丢线必须停住执行机构：
             底盘不清 target_rpm 会保持最后速度；
             升降是定时模式，不主动叫停会一直转。*/
        rc_stop_all();
    }

    /* ---- 1b) 有效摇杆数据超时：即使心跳/按键/非法摇杆帧仍在到达，
       只要超过超时窗口没有合法摇杆数据，手动模式下必须立刻归零，避免保持旧速度 ---- */
    if (g_rc_status.connected &&
        !stick_timed_out &&
        last_stick_ok_ms != 0u &&
        (uint32_t)(now - last_stick_ok_ms) >= RC_LINK_TIMEOUT_MS) {

        stick_timed_out = true;
        memset((void *)&g_rc_status.stick, 0, sizeof g_rc_status.stick);
        if (model == Chassis_Control || model == Arm_Control) {
            rc_stop_all();
        }
    }

    /* ---- 2) 没有新帧就结束 ---- */
    if (!RC_ready) return;

    /* ---- 2b) 快照：整帧在临界区里拷走，之后只解析本地副本 ----
       ISR 会在任意时刻用新帧覆盖 RC_message。如果"读帧头 → 清标志 → 读数据"
       中间来了新帧，就会拿到"头是旧的、数据是新的"，或者那一帧被静默吞掉。 */
    uint8_t n;
    taskENTER_CRITICAL();
    n = (uint8_t)RC_len;
    if (n > (uint8_t)RC_FRAME_MAX) n = (uint8_t)RC_FRAME_MAX;
    memcpy(rc_snap, (const void *)RC_message, n);
    RC_ready = 0u;
    taskEXIT_CRITICAL();

    uint8_t cmd = rc_snap[3];
    uint8_t len = rc_snap[2];
    g_rc_status.last_cmd = cmd;
    g_rc_status.last_len = len;

    /* ---- 3) 本协议是固定 14 字节定长帧：LEN 必须恒为 9 ----
       ⚠️ 这一步必须在"链路保活"之前：LEN 不合法的帧不能算链路有效，
          否则遥控器刷错固件时车会以为链路正常、永远不会触发丢线停机。 */
    if (len != RC_DATA_LEN) {
        g_rc_status.errors++;
        return;
    }

    /* ---- 4) 判断是按键数据还是摇杆数据，再按 model 分派 ---- */
    switch (cmd) {
        case RC_CMD_STICK: {
            uint16_t prev_frames = g_rc_status.frames;
            if (model == Chassis_Control) {
                RC_chassis();                       /* 摇杆 → 底盘 */
            } else if (model == Arm_Control) {
                RC_Arm();                           /* 摇杆 → 机械臂 */
            } else {
                /* Gray_Scale（循迹）：摇杆不参与控制，但仍校验帧合法性用于链路统计 */
                int16_t rx, ry, rw, rs;
                (void)rc_unpack_stick(&rx, &ry, &rw, &rs);
            }
            /* 仅当本帧摇杆数据合法通过校验时刷新链路保活 */
            if (g_rc_status.frames != prev_frames) {
                g_rc_status.last_frame_ms = now;
                g_rc_status.connected     = true;
            }
            break;
        }

        case RC_CMD_KEY:
            g_rc_status.last_frame_ms = now;
            g_rc_status.connected     = true;
            /* 取出按键数据判断：
                 为空（没有键按下）→ 不执行任何指令，只复位边沿检测状态；
                 非空（有键按下）  → 调用 RC_Key() 执行对应指令。 */
            if ((uint8_t)rc_snap[4] != 0u) {
                RC_Key();
            } else {
                previous_keys         = 0u;   /* 已全部松开，下次按下要重新算边沿 */
                g_rc_status.last_keys = 0u;
            }
            break;

        case RC_CMD_MODE:
        case RC_CMD_HEARTBEAT:
        case RC_CMD_DEBUG:
            g_rc_status.last_frame_ms = now;
            g_rc_status.connected     = true;
            /* 合法帧，仅用于保活 / 排查，不参与控制 */
            break;

        default:
            g_rc_status.errors++;
            break;
    }
}

/* ==========================================================================
 * 按键数据
 * ========================================================================== */

void RC_Key(void)
{
    uint8_t keys = rc_snap[4];

    g_rc_status.last_keys  = keys;
    g_rc_status.keys_seen |= keys;                  /* 排查：按过的位永不丢 */

    /* 排查：记录 keys 变化序列，用来反推每个物理键对应哪一位 */
    {
        uint8_t last = (g_rc_status.key_hist_n > 0u)
                     ? g_rc_status.key_hist[g_rc_status.key_hist_n - 1u] : 0xFFu;
        if (keys != last && g_rc_status.key_hist_n < 16u) {
            g_rc_status.key_hist[g_rc_status.key_hist_n++] = keys;
        }
    }

    /* 只有"新按下"才触发，按住不放不重复触发 */
    uint8_t pressed = (uint8_t)(keys & (uint8_t)~previous_keys);
    previous_keys = keys;
    if (pressed == 0u) return;

    /* ---- bit0：遥控(Chassis_Control) ⇄ 循迹(Gray_Scale) ----
       model 决定控制模式，system 在切模式时统一置为 Active（使能）。
       切模式立刻清零底盘速度与循迹残留动作，避免继承旧速度。 */
    if (pressed & RC_KEY_MODE) {
        Model_t prev = model;
        rc_clear_chassis_cmd();
        if (prev == Arm_Control) {
            (void)Lift_Stop();
        }
        if (prev == Gray_Scale) {
            motion            = None;
            finish_locked     = 0u;
            vision_motion_new = 0u;
            model             = Chassis_Control;
        } else {
            model                  = Gray_Scale;
            arm_force_fold_request = 1;   /* 进循迹：收起龙门（Servo_Control 执行）*/
        }
        system = Active;
        return;
    }

    /* ---- bit3：机械臂(Arm_Control) ⇄ 遥控(Chassis_Control) ----
       机械臂模式下底盘不动，摇杆只控机械臂。 */
    if (pressed & RC_KEY_ARM) {
        Model_t prev = model;
        rc_clear_chassis_cmd();
        if (prev == Arm_Control) {
            (void)Lift_Stop();
            model = Chassis_Control;
        } else {
            if (prev == Gray_Scale) {
                motion            = None;
                finish_locked     = 0u;
                vision_motion_new = 0u;
            }
            model = Arm_Control;
        }
        system = Active;
        return;
    }

    /* ---- bit1：夹爪 加紧 ⇄ 放松（Servo_Control 执行）---- */
    if (pressed & RC_KEY_CLAMP) {
        arm_toggle_clamp_request = 1;
        return;
    }

    /* ---- bit2：龙门 收起 ⇄ 放开（Servo_Control 执行）---- */
    if (pressed & RC_KEY_GANTRY) {
        arm_toggle_gantry_request = 1;
        return;
    }
}

void RC_chassis(void)
{
    int16_t rx, ry, rw, rs;
    if (!rc_unpack_stick(&rx, &ry, &rw, &rs)) return;

    float fx = Remote_Control_AxisNorm(rx);     /* 左摇杆 前后 */
    float fy = Remote_Control_AxisNorm(ry);     /* 右摇杆 左右（平移）*/
    float fw = Remote_Control_AxisNorm(rw);     /* 左摇杆 左右（转向）*/

    /* 取反：循迹时车体倒着走，Chassis_decode 正方向和"遥控往前推"相反。
       只写入期望速度，由 Chassis_control 以 5ms(200Hz) 周期叠角度环解算 target_rpm。 */
    float cmd_x = -fx * RC_VX_MAX;
    float cmd_y = -fy * RC_VY_MAX;
    float cmd_w = -fw * RC_W_MAX;

    taskENTER_CRITICAL();
    rc_cmd_vx    = cmd_x;
    rc_cmd_vy    = cmd_y;
    rc_cmd_omega = cmd_w;
    taskEXIT_CRITICAL();
}

void RC_Arm(void)
{
    int16_t rx, ry, rw, rs;
    if (!rc_unpack_stick(&rx, &ry, &rw, &rs)) return;

    Arm_Gantry(rx);     /* 左摇杆 前后 → 000 龙门 */
    Arm_Clamp (rw);     /* 左摇杆 左右 → 002 夹爪 */
    Arm_Lift  (rs);     /* 右摇杆 前后 → 001 升降 */
}

/* ==========================================================================
 * 三段式摇杆曲线
 *
 *   死区(0~110)  低速段(110~300)   中速段(300~600)   高速段(600~1000)
 *   ─────0─────  斜率小(除得多) ── 斜率=原来 ── 斜率大(除得少)──→ 1.0
 *
 *   三段从上一段终点接着算，连续；满杆(1000)严格等于 1.0，顶部不饱和。
 * ========================================================================== */

float Remote_Control_AxisNorm(int16_t v)
{
    float a = (v < 0) ? -(float)v : (float)v;   /* 取绝对值 */
    if (a <= (float)RC_DEADZONE) return 0.0f;   /* 死区 */

    float x  = a - (float)RC_DEADZONE;          /* 扣掉死区后的行程 0~890 */
    float y;

    if (a <= (float)RC_STAGE1_END) {
        y = x * RC_SLOPE_SLOW;                                  /* 低速段 */
    } else if (a <= (float)RC_STAGE2_END) {
        y = RC_Y_AT_SEG1_END
          + (x - (float)RC_SEG1_WIDTH) * RC_SLOPE_MID;          /* 中速段 */
    } else {
        y = RC_Y_AT_SEG2_END
          + (x - (float)(RC_SEG1_WIDTH + RC_SEG2_WIDTH)) * RC_SLOPE_HIGH;  /* 高速段 */
    }

    if (y > 1.0f) y = 1.0f;                     // 限幅
    return (v < 0) ? -y : y;
}
