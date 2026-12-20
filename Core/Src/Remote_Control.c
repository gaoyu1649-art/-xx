#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "Remote_Control.h"
#include "usart_user.h"
#include "comp_state.h"
#include "comp_mission.h"
#include "comp_servo.h"
#include "comp_chassis.h"
#include "comp_PID.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "led_show.h"
#include "cmsis_os.h"

static bool rc_connected;
static uint32_t last_frame_ms;

static void RC_Key(uint8_t keys);
static void RC_chassis(const RC_Stick *stick);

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

/* AUTO_RUN / MANUAL_FOLLOW 退出：立即清目标并刹车，未开始的自动/操控请求作废。
   已经在执行的单个舵机阻塞动作无法撤销，随后不会再发布自动动作。 */
static void rc_exit_tracking(void)
{
    rc_clear_chassis_cmd();
    taskENTER_CRITICAL();
    arm_force_fold_request = false;
    arm_place_request = false;
    arm_toggle_gantry_request = false;
    arm_toggle_clamp_request = false;
    motion = None;
    finish_locked = 0u;
    model = Chassis_Control;
    system = Active;
    (void)Mission_RequestExit(HAL_GetTick());
    taskEXIT_CRITICAL();
    Motor_Brake();
}

/* 解包摇杆帧 DATA（8 字节 = 4 个 int16 LE）。
   任一轴越界 → 整帧作废（防止错位半帧被当成有效数据）。*/
static bool rc_unpack_stick(RC_Stick *stick, uint32_t received_ms)
{
    const uint8_t *d = rc_snap + 4;

    int16_t ax = rc_le16(d + 0);
    int16_t ay = rc_le16(d + 2);
    int16_t aw = rc_le16(d + 4);
    int16_t as = rc_le16(d + 6);

    if (!rc_axis_valid(ax) || !rc_axis_valid(ay) ||
        !rc_axis_valid(aw) || !rc_axis_valid(as)) {
        rc_diag.bad_axes++;
        return false;
    }

    last_stick_ok_ms = received_ms;
    rc_diag.last_stick_ms = received_ms;
    rc_diag.sticks++;
    stick_timed_out  = false;

    *stick = (RC_Stick){ax, ay, aw, as};
    return true;
}

void Remote_Control_Start(void)
{
    rc_connected = false;
    last_frame_ms = 0u;
    previous_keys    = 0u;
    last_stick_ok_ms = 0u;
    stick_timed_out  = true;

    Mission_Reset(HAL_GetTick());
    /* WDT 只复位 MCU，相机可能还停在上一轮 LIGHT/READY；显式要求新 epoch。 */
    USART_Vision_RequestResync();
    model      = Chassis_Control;
    system     = Active;

    USART_User_Start();      /* 启动 UART5 单字节中断接收 */
}

static void rc_record_timeout(void)
{
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    rc_diag.timeout_ms = now;
    rc_diag.byte_age_ms = now - rc_diag.last_byte_ms;
    rc_diag.stick_age_ms = now - rc_diag.last_stick_ms;
    taskEXIT_CRITICAL();
}

void RC_Judge(void)
{
    static uint32_t last_run;
    uint32_t now = HAL_GetTick();
    uint32_t gap = now - last_run;
    if (last_run && gap > rc_diag.rx_max_gap_ms) rc_diag.rx_max_gap_ms = gap;
    last_run = now;

    const bool manual_allowed = Mission_ManualControlAllowed();
    if (rc_connected &&
        (uint32_t)(now - last_frame_ms) >= RC_LINK_TIMEOUT_MS) {

        rc_diag.link_timeouts++;
        rc_record_timeout();
        rc_connected = false;
        /* 保留最后观测到的按键电平：按住不放跨丢线也不能伪装成新按下沿。 */
        last_stick_ok_ms = 0u;
        stick_timed_out  = true;

        if (manual_allowed) rc_stop_all();
    }

    /* 心跳仍在也要独立检查摇杆超时。 */
    if (rc_connected &&
        !stick_timed_out &&
        (uint32_t)(now - last_stick_ok_ms) >= RC_LINK_TIMEOUT_MS) {

        rc_diag.stick_timeouts++;
        rc_record_timeout();
        stick_timed_out = true;
        if (manual_allowed && (model == Chassis_Control || model == Arm_Control)) {
            rc_stop_all();
        }
    }

    if (!RC_ready) return;

    /* 在临界区内取走整帧，避免被中断覆盖。 */
    uint8_t n;
    taskENTER_CRITICAL();
    uint32_t received_ms = RC_frame_ms;
    n = RC_len;
    if (n > (uint8_t)RC_FRAME_MAX) n = (uint8_t)RC_FRAME_MAX;
    memcpy(rc_snap, (const void *)RC_message, n);
    RC_ready = 0u;
    taskEXIT_CRITICAL();

    /* 自检或任务被延迟后，过期的动作不再执行，也不刷新保活。 */
    if ((uint32_t)(HAL_GetTick() - received_ms) >= RC_LINK_TIMEOUT_MS) {
        rc_diag.stale++;
        return;
    }

    uint8_t cmd = rc_snap[3];
    uint8_t len = rc_snap[2];

    /* UART5 已校验 CRC。只给按键命令兼容短帧，长度错误不得刷新保活。 */
    const bool short_key = cmd == RC_CMD_KEY && len == RC_KEY_SHORT_LEN;
    if (n != 5u + len || (len != RC_DATA_LEN && !short_key)) {
        return;
    }

    switch (cmd) {
        case RC_CMD_STICK: {
            RC_Stick stick;
            if (!rc_unpack_stick(&stick, received_ms)) return;
            if (Mission_ManualControlAllowed() && model == Chassis_Control) {
                RC_chassis(&stick);
            } else if (Mission_ManualControlAllowed() && model == Arm_Control) {
                Arm_Gantry(stick.x);
                Arm_Clamp(stick.w);
                Arm_Lift(stick.s);
            }
            /* 摇杆帧 DATA[8] 也携带实时按键掩码，20 Hz 连发更抗丢包；两路共用边沿检测。 */
            RC_Key(rc_snap[12]);
            break;
        }
        case RC_CMD_KEY:
        case RC_CMD_MODE:
        case RC_CMD_HEARTBEAT:
        case RC_CMD_DEBUG:
            break;
        default:
            return;
    }
    last_frame_ms = received_ms;
    rc_connected = true;
    if (cmd == RC_CMD_KEY) RC_Key(rc_snap[4]);
}

static void RC_Key(uint8_t keys)
{
    /* 只有"新按下"才触发，按住不放不重复触发 */
    uint8_t pressed = Mission_KeyEdges(keys, &previous_keys);
    if (pressed == 0u) return;

    /* K2/VR2：右摇杆按压只切 RGB 输出；任何使命/遥控/机械臂/循迹状态都可使用。 */
    if (pressed & RC_KEY_RGB_TOGGLE) LedShow_Toggle();

    /* K3 蓝方、K8 红方。循迹中任一键只退出，避免在路口临时换边。 */
    const uint8_t track_keys = RC_KEY_TRACK_BLUE | RC_KEY_TRACK_RED;
    if (pressed & track_keys) {
        uint32_t now = HAL_GetTick();
        MissionState_t state = mission_state;

        /* 自动/简单循迹进行中：任一循迹键的新按下沿只负责退出。 */
        if (state == MISSION_AUTO_RUN || state == MISSION_MANUAL_FOLLOW) {
            rc_exit_tracking();
            return;
        }

        if (state == MISSION_STANDBY || state == MISSION_AUTO_DONE) {
            /* 两键同时按仍按原逻辑忽略。 */
            if ((keys & track_keys) == track_keys) return;

            if (!auto_used && state == MISSION_STANDBY) {
                if (!USART_Vision_ReadyFresh(now)) {
                    USART_Vision_NoteReadyReject(now);
                    return;
                }
                uint8_t route = USART_Vision_TrySelectRoute(now);
                if (route == 0u) return;   /* 未满/过期/无多数：不改模型、不收臂、不发 S、不消耗 */

                uint8_t field = (pressed & RC_KEY_TRACK_RED) ? (uint8_t)FIELD_RED
                                                               : (uint8_t)FIELD_BLUE;
                Model_t prev = model;
                rc_clear_chassis_cmd();
                if (prev == Arm_Control) (void)Lift_Stop();
                taskENTER_CRITICAL();
                arm_force_fold_request = false;   /* 握手确认后才允许收臂 */
                arm_toggle_gantry_request = false;
                arm_toggle_clamp_request = false;
                arm_place_request = false;
                if (Mission_BeginStart(route, field, now)) {
                    track_field = (field == (uint8_t)FIELD_RED) ? FIELD_RED : FIELD_BLUE;
                    model = Chassis_Control;
                    system = Active;
                } else {
                    USART_Vision_ResetState();
                }
                taskEXIT_CRITICAL();
                return;
            }

            if (auto_used) {
                Model_t prev = model;
                rc_clear_chassis_cmd();
                if (prev == Arm_Control) (void)Lift_Stop();
                taskENTER_CRITICAL();
                arm_toggle_gantry_request = false;
                arm_toggle_clamp_request = false;
                arm_place_request = false;
                if (Mission_EnterManualFollow(now)) {
                    arm_force_fold_request = true;   /* 每次进入都重新请求放倒，底盘等回执/不忙/已放倒 */
                    model = Gray_Scale;
                    motion = None;
                    finish_locked = 0u;
                    system = Active;
                }
                taskEXIT_CRITICAL();
                return;
            }
        }
        /* INIT：电控自身已初始化但视觉没有就绪时，人工按循迹进无视觉的直线保底。
           视觉已经就绪的那一瞬不走保底，让下一次循环先正常进 STANDBY；
           STARTING 或自身/舵机尚未初始化完成时仍只跟踪按键，不产生动作。 */
        if (state == MISSION_INIT && mission_self_ready &&
            !USART_Vision_ReadyFresh(now)) {
            if ((keys & track_keys) == track_keys) return;   /* 两键同时按忽略 */
            uint8_t field = (pressed & RC_KEY_TRACK_RED) ? (uint8_t)FIELD_RED
                                                           : (uint8_t)FIELD_BLUE;
            Model_t prev = model;
            rc_clear_chassis_cmd();
            /* 视觉未就绪时也可先用手动机械臂夹方块；切入保底自动前必须停止升降电机。 */
            if (prev == Arm_Control) (void)Lift_Stop();
            taskENTER_CRITICAL();
            arm_toggle_gantry_request = false;
            arm_toggle_clamp_request = false;
            arm_place_request = false;
            if (Mission_EnterVisionFallback(field, now)) {
                /* 纯灰度自动，默认二道 'w'；不点亮初始化绿灯、不打开视觉灯色接收。 */
                vision_route = 'w';
                track_field = (field == (uint8_t)FIELD_RED) ? FIELD_RED : FIELD_BLUE;
                arm_force_fold_request = true;
                motion = None;
                finish_locked = 0u;
                model = Gray_Scale;
                system = Active;
            }
            taskEXIT_CRITICAL();
            return;
        }
        /* INIT（自身未就绪或视觉刚就绪）/ STARTING：仅跟踪 previous_keys，不产生动作。 */
        return;
    }

    /* 其余键只在初始化完成后的普通待命/终点完成后可用。 */
    if (!Mission_ManualControlAllowed()) return;

    /* 机械臂模式下底盘保持静止。 */
    if (pressed & RC_KEY_ARM) {
        Model_t prev = model;
        rc_clear_chassis_cmd();
        if (prev == Arm_Control) {
            (void)Lift_Stop();
            model = Chassis_Control;
        } else {
            model = Arm_Control;
        }
        system = Active;
        return;
    }

    if (pressed & RC_KEY_CLAMP) {
        arm_toggle_clamp_request = 1;
        return;
    }

    if (pressed & RC_KEY_GANTRY) {
        arm_toggle_gantry_request = 1;
        return;
    }
}

static void RC_chassis(const RC_Stick *stick)
{
    float fx = Remote_Control_AxisNorm(stick->x);     /* 左摇杆 前后 */
    float fy = Remote_Control_AxisNorm(stick->y);     /* 右摇杆 左右（平移）*/
    float fw = Remote_Control_AxisNorm(stick->w);     /* 左摇杆 左右（转向）*/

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
