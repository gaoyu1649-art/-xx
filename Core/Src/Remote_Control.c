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
#include "led_show.h"

static bool rc_yilianjie;
static uint32_t rc_zuihou_zhen_ms;

static void RC_Key(uint8_t anjian);
static void RC_chassis(const RC_Stick *yaogan);

volatile float rc_mingling_vx    = 0.0f;
volatile float rc_mingling_vy    = 0.0f;
volatile float rc_mingling_omega = 0.0f;

/* 上一帧按键（边沿检测：只有"新按下"才触发动作）*/
static uint8_t rc_shangci_anjian;

/* 最近一次收到【有效摇杆帧】的时刻，防止仅剩心跳/非法摇杆帧时底盘保持旧速度 */
static uint32_t rc_zuihou_yaogan_ok_ms;
static bool     rc_yaogan_chaoshi;

/* 本拍帧快照：在临界区里从 RC_zhen 整帧拷一份，之后所有解析都读这份 */
static uint8_t rc_kuaizhao[RC_FRAME_MAX];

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
    rc_mingling_vx    = 0.0f;
    rc_mingling_vy    = 0.0f;
    rc_mingling_omega = 0.0f;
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
static bool rc_unpack_stick(RC_Stick *yaogan)
{
    const uint8_t *d = rc_kuaizhao + 4;

    int16_t ax = rc_le16(d + 0);
    int16_t ay = rc_le16(d + 2);
    int16_t aw = rc_le16(d + 4);
    int16_t as = rc_le16(d + 6);

    if (!rc_axis_valid(ax) || !rc_axis_valid(ay) ||
        !rc_axis_valid(aw) || !rc_axis_valid(as)) {
        return false;
    }

    rc_zuihou_yaogan_ok_ms = HAL_GetTick();
    rc_yaogan_chaoshi  = false;

    *yaogan = (RC_Stick){ax, ay, aw, as};
    return true;
}

void Remote_Control_Start(void)
{
    rc_yilianjie = false;
    rc_zuihou_zhen_ms = 0u;
    rc_shangci_anjian    = 0u;
    rc_zuihou_yaogan_ok_ms = 0u;
    rc_yaogan_chaoshi  = false;

    model      = Chassis_Control;
    system     = Active;

    USART_User_Start();      /* 启动 UART5 单字节中断接收 */
    USART_Vision_RequestResync();   /* 冷启动：发 N 把相机拉回数字识别、清旧 epoch */
}

void RC_Judge(void)
{
    uint32_t now = HAL_GetTick();

    if (rc_yilianjie &&
        (uint32_t)(now - rc_zuihou_zhen_ms) >= RC_LINK_TIMEOUT_MS) {

        rc_yilianjie = false;
        rc_shangci_anjian    = 0u;
        rc_zuihou_yaogan_ok_ms = 0u;
        rc_yaogan_chaoshi  = true;

        rc_stop_all();
    }

    /* 心跳仍在也要独立检查摇杆超时。 */
    if (rc_yilianjie &&
        !rc_yaogan_chaoshi &&
        rc_zuihou_yaogan_ok_ms != 0u &&
        (uint32_t)(now - rc_zuihou_yaogan_ok_ms) >= RC_LINK_TIMEOUT_MS) {

        rc_yaogan_chaoshi = true;
        if (model == Chassis_Control || model == Arm_Control) {
            rc_stop_all();
        }
    }

    if (!RC_zhen_jiuxu) return;

    /* 在临界区内取走整帧，避免被中断覆盖。 */
    uint8_t n;
    taskENTER_CRITICAL();
    n = RC_zhen_changdu;
    if (n > (uint8_t)RC_FRAME_MAX) n = (uint8_t)RC_FRAME_MAX;
    memcpy(rc_kuaizhao, (const void *)RC_zhen, n);
    RC_zhen_jiuxu = 0u;
    taskEXIT_CRITICAL();

    uint8_t cmd = rc_kuaizhao[3];
    uint8_t len = rc_kuaizhao[2];

    /* UART5 已校验 CRC。只给按键命令兼容短帧，长度错误不得刷新保活。 */
    const bool short_key = cmd == RC_CMD_KEY && len == RC_KEY_SHORT_LEN;
    if (n != 5u + len || (len != RC_DATA_LEN && !short_key)) {
        return;
    }

    switch (cmd) {
        case RC_CMD_STICK: {
            RC_Stick yaogan;
            if (!rc_unpack_stick(&yaogan)) return;
            if (vision_stage == VISION_STARTING) break;   /* 视觉握手期间不接受手动摇杆 */
            if (model == Chassis_Control) {
                RC_chassis(&yaogan);
            } else if (model == Arm_Control) {
                Arm_Gantry(yaogan.x);
                Arm_Clamp(yaogan.w);
                Arm_Lift(yaogan.s);
            }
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
    rc_zuihou_zhen_ms = now;
    rc_yilianjie = true;
    if (cmd == RC_CMD_KEY) RC_Key(rc_kuaizhao[4]);
}

static void RC_Key(uint8_t anjian)
{
    /* 只有"新按下"才触发，按住不放不重复触发 */
    uint8_t anxia_anjian = (uint8_t)(anjian & (uint8_t)~rc_shangci_anjian);
    rc_shangci_anjian = anjian;
    if (anxia_anjian == 0u) return;
    if (vision_stage == VISION_STARTING) return;   /* 握手期间只跟踪按键沿，不执行动作 */

    /* K2/VR2 右摇杆按压：只切换灯带开/关，不影响任何控制 */
    if (anxia_anjian & RC_KEY_RGB_TOGGLE) {
        LedShow_Toggle();
        return;
    }

    /* K3 蓝方、K8 红方。循迹中任一键只退出，避免在路口临时换边。 */
    const uint8_t xunji_anjian = RC_KEY_TRACK_BLUE | RC_KEY_TRACK_RED;
    if (anxia_anjian & xunji_anjian) {
        Model_t shangci_moshi = model;
        if (shangci_moshi != Gray_Scale && (anjian & xunji_anjian) == xunji_anjian) return;
        rc_clear_chassis_cmd();
        if (shangci_moshi == Arm_Control) {
            (void)Lift_Stop();
        }
        if (shangci_moshi == Gray_Scale) {
            motion            = None;
            finish_locked     = 0u;
            model             = Chassis_Control;
        } else {
            const uint32_t now = HAL_GetTick();
            if (!USART_Vision_ReadyFresh(now)) return;   /* READY 过期/未锁存：这次按键不算 */
            const uint8_t luxian = USART_Vision_TrySelectRoute(now);  /* 冻结 5 槽数字窗并选路 */
            if (luxian == 0u) return;               /* 未满/过期/无多数：这次按键不算 */
            track_field = (anxia_anjian & RC_KEY_TRACK_RED) ? FIELD_RED : FIELD_BLUE;
            USART_Vision_BeginStart();     /* 进入 STARTING，服务层发 S；ACK 后才 model=Gray_Scale + 收臂 */
        }
        system = Active;
        return;
    }

    /* 机械臂模式下底盘保持静止。 */
    if (anxia_anjian & RC_KEY_ARM) {
        Model_t shangci_moshi = model;
        rc_clear_chassis_cmd();
        if (shangci_moshi == Arm_Control) {
            (void)Lift_Stop();
            model = Chassis_Control;
        } else {
            if (shangci_moshi == Gray_Scale) {
                motion            = None;
                finish_locked     = 0u;
            }
            model = Arm_Control;
        }
        system = Active;
        return;
    }

    if (anxia_anjian & RC_KEY_CLAMP) {
        arm_toggle_clamp_request = 1;
        return;
    }

    if (anxia_anjian & RC_KEY_GANTRY) {
        arm_toggle_gantry_request = 1;
        return;
    }
}

static void RC_chassis(const RC_Stick *yaogan)
{
    float fx = Remote_Control_AxisNorm(yaogan->x);     /* 左摇杆 前后 */
    float fy = Remote_Control_AxisNorm(yaogan->y);     /* 右摇杆 左右（平移）*/
    float fw = Remote_Control_AxisNorm(yaogan->w);     /* 左摇杆 左右（转向）*/

    /* 取反：循迹时车体倒着走，Chassis_decode 正方向和"遥控往前推"相反。
       只写入期望速度，由 Chassis_control 以 5ms(200Hz) 周期叠角度环解算 target_rpm。 */
    float mingling_x = -fx * RC_VX_MAX;
    float mingling_y = -fy * RC_VY_MAX;
    float mingling_w = -fw * RC_W_MAX;

    taskENTER_CRITICAL();
    rc_mingling_vx    = mingling_x;
    rc_mingling_vy    = mingling_y;
    rc_mingling_omega = mingling_w;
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
