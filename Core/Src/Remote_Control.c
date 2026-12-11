
#include "Remote_Control.h"
#include "usart.h"
#include "usart_user.h"          /* 无（仅保留头依赖，实际未用）*/
#include "comp_servo.h"           /* arm_*_request 动作请求标志 */
#include "comp_state.h"           /* System_t system：工作模式 */
#include "cmsis_os.h"
#include <string.h>

static CarMode rc_system_to_car_mode(System_t s)
{
    switch (s) {
        case Active:          return CAR_AUTO;    /* 循迹 */
        case Chassis_Control: return CAR_DRIVE;   /* 遥控 */
        case Arm_Control:     return CAR_ARM;     /* 机械臂 */
        default:              return CAR_STOP;    /* Stop / Inactive */
    }
}

/* ==========================================================================
 * 私有状态
 * ========================================================================== */

enum { RC_RING = 128 };

typedef struct
{
    uint32_t tick;
    uint8_t  byte;
} RcSample;

static RcSample           ring[RC_RING];
static volatile unsigned  head, tail;      /* ISR 写 head，任务写 tail */
static volatile bool      gap;             /* UART 出错：丢弃残帧 */
static uint8_t            rx_byte;

static uint8_t            frame[RC_FRAME_MAX];   /* 组帧缓冲 */
static uint8_t            used;                  /* 已缓存字节数 */

volatile Remote_Status    g_rc_status;            /* 对外状态（Live Watch 可看）*/
static uint8_t            previous_keys;         /* 上一帧按键（边沿检测）*/

/* ==========================================================================
 * 工具：CRC8 / 小端 int16 / 轴范围
 * ========================================================================== */

static uint8_t Remote_Control_CRC8(const uint8_t *bytes, unsigned length)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; bit++) {
            if (crc & 0x80u) crc = (uint8_t)((crc << 1) ^ RC_CRC_POLY);
            else             crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static int16_t Remote_Control_LE16(const uint8_t *bytes)
{
    int32_t v = bytes[0] + (int32_t)bytes[1] * 256;
    if (v >= 32768) v -= 65536;
    return (int16_t)v;
}

static bool Remote_Control_AxisValid(int16_t axis)
{
    return axis >= RC_AXIS_MIN && axis <= RC_AXIS_MAX;
}

/* ==========================================================================
 * 内部：从组帧缓冲里丢 n 个字节（逐字节重同步用）
 * ========================================================================== */

static void rc_discard(unsigned n)
{
    if (n >= used) { used = 0; return; }
    used = (uint8_t)(used - n);
    memmove(frame, frame + n, used);
}

/* ==========================================================================
 * 内部：按键处理（只在"按下瞬间"触发一次）
 * ========================================================================== */

static void rc_handle_keys(uint8_t keys)
{
    uint8_t pressed = (uint8_t)(keys & (uint8_t)~previous_keys);
    previous_keys = keys;
    if (pressed == 0u) return;

    /* 切模式的安全判定：只看会驱车的两个轴，容差放到 300。
       ⚠️ 原来要求 x/y/w 三个轴都在 ±110 内，遥控器静止时只要有个轴不归零就永远不响应。 */
    const int16_t kCenterTol = 300;
    bool centered = (g_rc_status.stick.x <= kCenterTol && g_rc_status.stick.x >= -kCenterTol) &&
                    (g_rc_status.stick.w <= kCenterTol && g_rc_status.stick.w >= -kCenterTol);

    /* ---- bit0：遥控(Chassis_Control) ⇄ 循迹(Active) ---- */
    if (pressed & RC_KEY_MODE) {
        if (!centered) { previous_keys = 0u; return; }
        bool to_track = (system != Active);
        system = to_track ? Active : Chassis_Control;
        track_done = false;
        if (to_track) arm_force_fold_request = 1;   /* 进循迹：收起龙门（Servo_Control 执行）*/
        return;
    }

    /* ---- bit1：机械臂(Arm_Control) ⇄ 遥控(Chassis_Control) ----
       机械臂模式下底盘不动，所以不需要摇杆回中判定。 */
    if (pressed & RC_KEY_ARM) {
        system = (system == Arm_Control) ? Chassis_Control : Arm_Control;
        return;
    }

    /* ---- bit3：夹爪 加紧 ⇄ 放松（Servo_Control 执行）---- */
    if (pressed & RC_KEY_CLAMP) {
        arm_toggle_clamp_request = 1;
        return;
    }

    /* ---- bit4：龙门 收起 ⇄ 放开（Servo_Control 执行）---- */
    if (pressed & RC_KEY_GANTRY) {
        arm_toggle_gantry_request = 1;
        return;
    }
}

/* ==========================================================================
 * 内部：一帧校验通过后的解析
 * ========================================================================== */

static void rc_parse_stick(const uint8_t *data, uint32_t tick)
{
    RcStick s;
    s.x    = Remote_Control_LE16(data + 0);
    s.y    = Remote_Control_LE16(data + 2);
    s.w    = Remote_Control_LE16(data + 4);
    s.s    = Remote_Control_LE16(data + 6);
    s.keys = data[8];

    /* 任一轴越界 → 整帧丢弃（防止半帧/错位被当成有效数据）*/
    if (!Remote_Control_AxisValid(s.x) || !Remote_Control_AxisValid(s.y) ||
        !Remote_Control_AxisValid(s.w) || !Remote_Control_AxisValid(s.s)) {
        g_rc_status.errors++;
        return;
    }

    g_rc_status.stick         = s;
    g_rc_status.keys_seen    |= s.keys;        /* 排查：记录按过的所有键 */

    /* 排查：记录 keys 的变化序列，用来反推每个物理键对应哪一位 */
    {
        uint8_t last = (g_rc_status.key_hist_n > 0u)
                     ? g_rc_status.key_hist[g_rc_status.key_hist_n - 1u] : 0xFFu;
        if (s.keys != last && g_rc_status.key_hist_n < 16u) {
            g_rc_status.key_hist[g_rc_status.key_hist_n++] = s.keys;
        }
    }
    g_rc_status.last_frame_ms = tick;
    g_rc_status.connected     = true;
    g_rc_status.frames++;

    rc_handle_keys(s.keys);
}

/* ==========================================================================
 * 生命周期
 * ========================================================================== */

void Remote_Control_Start(void)
{
    memset((void *)ring, 0, sizeof ring);
    head = tail = 0u;
    gap  = false;
    used = 0u;
    memset((void *)&g_rc_status, 0, sizeof g_rc_status);

    /* 上电默认遥控模式（System_t 里 Active = 0，不初始化就会一上电就循迹）*/
    system     = Chassis_Control;
    track_done = false;

    previous_keys  = 0u;

    /* 启动 UART5 单字节中断接收 */
    (void)HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
}

/* ==========================================================================
 * 数据输入（ISR 上下文）
 * ========================================================================== */

static void Remote_Control_PushByte(uint8_t byte, uint32_t now_ms)
{
    unsigned next = (head + 1u) % RC_RING;
    if (next == tail) {
        /* 缓冲满：丢最老的（tail 前进一格）—— 保证最新数据能进来 */
        tail = (tail + 1u) % RC_RING;
    }
    ring[head].tick = now_ms;
    ring[head].byte = byte;
    head = next;
}

/* ==========================================================================
 * UART5 回调（本文件接管，car_radio.c 不再参与编译）
 * ========================================================================== */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart5) return;

    /* 注意：中断里只做"存字节"，不做组帧 */
    Remote_Control_PushByte(rx_byte, HAL_GetTick());

    (void)HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart4) {
        /* 视觉：出错必须重启 DMA，否则视觉永久静默 */
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart4,
                    (uint8_t *)receive_message, RX_BUF_SIZE);
        return;
    }

    if (uart != &huart5) return;

    /* 遥控：丢残帧并重挂接收 */
    gap = true;
    g_rc_status.errors++;
    (void)HAL_UART_AbortReceive(&huart5);
    (void)HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
}

/* ==========================================================================
 * 数据处理（任务上下文）
 * ========================================================================== */

void Remote_Control_Poll(void)
{
    uint32_t now = HAL_GetTick();

    /* ---- 1) 从环形缓冲取字节，逐字节组帧 ---- */
    for (unsigned guard = 0; guard < RC_RING; guard++) {
        RcSample smp;

        taskENTER_CRITICAL();
        if (gap) {
            tail = head;
            used = 0u;
            gap  = false;
        }
        if (head == tail) {
            taskEXIT_CRITICAL();
            break;
        }
        smp  = ring[tail];
        tail = (tail + 1u) % RC_RING;
        g_rc_status.rx_bytes++;
        taskEXIT_CRITICAL();

        if (used >= RC_FRAME_MAX) used = 0u;
        frame[used++] = smp.byte;

        /* 找帧头：不是 AA 55 就丢 1 字节重来 */
        for (;;) {
            if (used == 0u) break;

            if (frame[0] != (uint8_t)RC_HDR0 ||
                (used >= 2u && frame[1] != (uint8_t)RC_HDR1)) {
                rc_discard(1u);
                continue;
            }
            if (used < 3u) break;                       /* 长度还没到 */

            uint8_t len = frame[2];
            if (len > (RC_FRAME_MAX - 5u)) {            /* 长度非法 */
                rc_discard(1u);
                continue;
            }

            uint8_t frame_size = (uint8_t)(5u + len);
            if (used < frame_size) break;               /* 半帧，等后续字节 */

            /* CRC8 覆盖 LEN + CMD + DATA */
            if (Remote_Control_CRC8(frame + 2, (unsigned)len + 2u) !=
                frame[frame_size - 1u]) {
                g_rc_status.errors++;
                rc_discard(1u);                         /* 逐字节重同步 */
                continue;
            }

            /* ---- 校验通过：记录 LEN/CMD 供排查，然后解析 ---- */
            g_rc_status.last_len = len;
            g_rc_status.last_cmd = frame[3];

            if (frame[3] == (uint8_t)RC_CMD_STICK && len >= RC_STICK_LEN) {
                if (now - smp.tick < RC_STALE_FRAME_MS) {
                    rc_parse_stick(frame + 4, smp.tick);
                } else {
                    g_rc_status.errors++;      /* CRC 对但帧太旧 */
                }
            } else {
                g_rc_status.errors++;          /* CRC 对但 CMD/LEN 不认识 */
            }
            rc_discard(frame_size);
            break;
        }
    }

    /* ---- 3) 链路超时 ---- */
    if (g_rc_status.connected && (uint32_t)(now - g_rc_status.last_frame_ms) >= RC_LINK_TIMEOUT_MS) {
        g_rc_status.connected = false;
        memset((void *)&g_rc_status.stick, 0, sizeof g_rc_status.stick);
        previous_keys = 0u;

        /* ★ 丢线【不改模式】：
             Remote_Control_Drive() 内部已经检查 g_rc_status.connected，丢线就输出 0，
             车会自然停住，不需要再动 system。
             而且 System_t 里已经没有 Stop 了（Stop 现在属于 Motion_t），
             在这里写 system = Stop 会把一个越界值(=4)塞进 4 值枚举。 */
    }
}

/* ==========================================================================
 * 摇杆 → 底盘速度
 * ========================================================================== */

/* ==================== 摇杆 → 归一化（三段式）====================
   输入：原始轴值 -1000 ~ +1000
   输出：-1.0 ~ +1.0（死区内严格 0）

   段划分见 Remote_Control.h：
     |v| <= 110         → 0（死区）
     110 ~ 300          → 斜率 RC_SLOPE_SLOW（小，除得多 → 细调）
     300 ~ 600          → 斜率 RC_SLOPE_MID （= 原来的线性斜率）
     600 ~ 1000         → 斜率 RC_SLOPE_HIGH（大，除得少 → 快速到满速）

   每段都从上一段的终点值接着算，保证连续；满杆正好 1.0。
   正负完全对称（取绝对值算完再还原符号）。 */
float Remote_Control_AxisNorm(int16_t v)
{
    float a = (v < 0) ? -(float)v : (float)v;   /* 取绝对值 */
    if (a <= (float)RC_DEADZONE) return 0.0f;   /* 死区 */

    float x  = a - (float)RC_DEADZONE;          /* 扣掉死区后的行程 0 ~ 890 */
    float y;

    if (a <= (float)RC_STAGE1_END) {
        /* 低速段：从 0 起按小斜率走 */
        y = x * RC_SLOPE_SLOW;
    } else if (a <= (float)RC_STAGE2_END) {
        /* 中速段：接低速段终点，按原斜率走 */
        y = RC_Y_AT_SEG1_END
          + (x - (float)RC_SEG1_WIDTH) * RC_SLOPE_MID;
    } else {
        /* 高速段：接中速段终点，按大斜率走 */
        y = RC_Y_AT_SEG2_END
          + (x - (float)(RC_SEG1_WIDTH + RC_SEG2_WIDTH)) * RC_SLOPE_HIGH;
    }

    if (y > 1.0f) y = 1.0f;                     /* 保险：不外扩 */
    return (v < 0) ? -y : y;
}

void Remote_Control_Drive(float *vx, float *vy, float *omega)
{
    if (vx == NULL || vy == NULL || omega == NULL) return;

    *vx = *vy = *omega = 0.0f;

    if (system != Chassis_Control || !g_rc_status.connected) return;

    float fx = Remote_Control_AxisNorm(g_rc_status.stick.x);   /* 左摇杆 前后 */
    float fy = Remote_Control_AxisNorm(g_rc_status.stick.y);   /* 右摇杆 左右（平移）*/
    float fw = Remote_Control_AxisNorm(g_rc_status.stick.w);   /* 左摇杆 左右（转向）*/

    *vx    = -fx * RC_VX_MAX;                  /* ★ 取反：车体倒着走 */
    *vy    = -fy * RC_VY_MAX;                  /* ★ 取反 */
    *omega = -fw * RC_W_MAX;                   /* ★ 也取反 */
}

/* ==========================================================================
 * 兼容层：给 rw.c / freertos.c 沿用旧调用点
 * ========================================================================== */

CarControl Radio_Read(void)
{
    CarControl c;
    taskENTER_CRITICAL();
    c.mode              = rc_system_to_car_mode(system);
    c.stick             = g_rc_status.stick;
    c.received          = g_rc_status.last_frame_ms;
    c.previous_keys     = previous_keys;
    c.connected         = g_rc_status.connected;
    c.yaw_centered      = true;
    c.yaw_ready         = true;
    c.yaw_center_since  = 0u;
    taskEXIT_CRITICAL();
    return c;
}

