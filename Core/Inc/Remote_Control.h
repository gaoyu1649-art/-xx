#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* ==========================================================================
 * 遥控线序协议（固定 14 字节定长帧，与 RC_Remote 端 rc_lora.c 一致）
 *
 *   偏移 0  1  2      3    4 .. 12          13
 *        AA 55 LEN=09 CMD  DATA[9]          CRC8
 *
 *   CRC8：poly 0x07、初值 0，覆盖 LEN + CMD + DATA[9] = 11 字节，即 frame[2..12]
 *
 *   CMD = 0x01 摇杆   DATA = x,y,w,s (int16 小端 ±1000) + keys，9 字节全填
 *   CMD = 0x02 按键   DATA = keys，后 8 字节补 0x00（也要发）
 *   CMD = 0x03 模式   DATA = mode，后 8 字节补 0x00
 *   CMD = 0x10 心跳   DATA = 9 字节全 0x00
 *   CMD = 0x20 调试   DATA = 前 n 字节负载（n <= 9），其余 0x00
 *
 *   ⚠️ LEN 恒为 9：任何 LEN != 9 的帧一律丢弃（不接受变长帧）。
 * ========================================================================== */

#define RC_HDR0            0xAAu
#define RC_HDR1            0x55u

#define RC_CMD_STICK       0x01u    /* 摇杆数据（参与控制）*/
#define RC_CMD_KEY         0x02u    /* 按键数据（参与控制）*/
#define RC_CMD_MODE        0x03u    /* 遥控器模式（仅保活/排查）*/
#define RC_CMD_HEARTBEAT   0x10u    /* 心跳（仅保活）*/
#define RC_CMD_DEBUG       0x20u    /* 调试负载（仅排查）*/

#define RC_DATA_LEN        9u       /* DATA 固定长度 */

#define RC_MAX_DATA        9u                           /* 允许的最大 LEN */
#define RC_FRAME_MAX       14u                          /* 固定整帧长度 = 5 + 9 */
#define RC_CRC_POLY        0x07u

#define RC_AXIS_MIN        (-1000)
#define RC_AXIS_MAX        (1000)

/* ==========================================================================
 * 按键位
 * ⚠️ 待实车确认：实测 keys_seen = 0x60(bit5|bit6) 是在【旧协议】摇杆帧里采到的，
 *    新协议按键独立成帧后需要重新按一遍实测，再定这四位。
 * ========================================================================== */

#define RC_KEY_MODE        (1u << 0)   /* bit0：遥控 ⇄ 循迹 切换 */
#define RC_KEY_CLAMP       (1u << 1)   /* bit1：夹爪 加紧(2200) ⇄ 放松(1000) */
#define RC_KEY_GANTRY      (1u << 2)   /* bit2：龙门 收起(2500) ⇄ 放开(1500) */
#define RC_KEY_ARM         (1u << 3)   /* bit3：机械臂模式 ⇄ 遥控 */

/* ==========================================================================
 * 链路 / 摇杆曲线
 * ========================================================================== */

#define RC_LINK_TIMEOUT_MS  350u     /* 无有效帧超过该时间 → 判丢线 */

#define RC_DEADZONE         110      /* 摇杆死区 */

#define RC_VX_MAX           0.15f    /* 满杆前后（取反前）*/
#define RC_VY_MAX           0.15f    /* 满杆平移（取反前）*/
#define RC_W_MAX            1.20f    /* 满杆转向（取反后）*/

#define RC_STAGE1_END       300      /* 低速段终点（摇杆原始值 110~300）*/
#define RC_STAGE2_END       600      /* 中速段终点（摇杆原始值 300~600）*/
                                     /* 600~1000 为高速段 */

#define RC_SLOW_ATTEN       1.5f     /* 低速段斜率 = 中速段 / 这个值（越大越细）*/

#define RC_SEG1_WIDTH       (RC_STAGE1_END - RC_DEADZONE)      /* 190 */
#define RC_SEG2_WIDTH       (RC_STAGE2_END - RC_STAGE1_END)    /* 300 */
#define RC_SEG3_WIDTH       (RC_AXIS_MAX   - RC_STAGE2_END)    /* 400 */

#define RC_SLOPE_MID        (1.0f / (float)(RC_AXIS_MAX - RC_DEADZONE))   /* 1/890 */
#define RC_SLOPE_SLOW       (RC_SLOPE_MID / RC_SLOW_ATTEN)
#define RC_Y_AT_SEG1_END    ((float)RC_SEG1_WIDTH * RC_SLOPE_SLOW)
#define RC_Y_AT_SEG2_END    (RC_Y_AT_SEG1_END + (float)RC_SEG2_WIDTH * RC_SLOPE_MID)

/* ★ 高速段（最外层）增益：乘在"反算斜率"上。
   =1.0 时满杆严格等于 1.0（第三段只比中段陡 16%，几乎没手感差别）；
   调大 → 600 以上明显更冲，代价是满速提前（杆量还没到底就到 1.0 封顶）。
   ⚠️ 这条曲线【底盘和机械臂共用】。但机械臂还乘了 ARM_NORM_GAIN(2.0)，
      在杆量 ~610 就已经封顶，所以改这里对机械臂几乎无感，主要作用在底盘。
      想让机械臂顶端更冲 → 改 comp_servo.c 的 ARM_NORM_GAIN。 */
#define RC_HIGH_GAIN        1.8f

#define RC_SLOPE_HIGH       ((1.0f - RC_Y_AT_SEG2_END) / (float)RC_SEG3_WIDTH * RC_HIGH_GAIN)

/* ==========================================================================
 * 数据结构
 * ========================================================================== */

/* 一帧摇杆数据：四个轴 -1000 ~ +1000 */
typedef struct {
    int16_t x, y, w, s;
} RC_Stick;

/* 对外状态（Live Watch 可看）*/
typedef struct {
    RC_Stick stick;             /* 最新一帧摇杆值 */

    uint32_t last_frame_ms;     /* 最后一帧有效数据的时刻 */
    uint16_t frames;            /* 累计好帧数 */
    uint16_t errors;            /* 累计错误数 */
    uint32_t rx_bytes;          /* 累计从 UART5 收到的原始字节数 */

    bool     connected;         /* 链路是否在线 */

    uint8_t  last_len;          /* 上一个通过校验的帧的 LEN（排查用）*/
    uint8_t  last_cmd;          /* 上一个通过校验的帧的 CMD（排查用）*/
    uint8_t  last_keys;         /* 最后一次按键帧的位图 */

    uint8_t  keys_seen;         /* 开机以来按过的所有位（按位或累积）*/
    uint8_t  key_hist[16];      /* keys 变化序列（排查按键位映射）*/
    uint8_t  key_hist_n;
} Remote_Status;

extern volatile Remote_Status g_rc_status;

/* 遥控底盘期望速度（由 RC_chassis 更新，Chassis_control 每 5ms 结合角度环解算给四轮）*/
extern volatile float rc_cmd_vx;
extern volatile float rc_cmd_vy;
extern volatile float rc_cmd_omega;

/* ==========================================================================
 * 接口
 * ========================================================================== */

/* 初始化（清状态 + 启动 UART5 接收）。必须在调度器起来之后调。 */
void  Remote_Control_Start(void);

/* 主入口：有新帧了吗？按键数据 → RC_Key；摇杆数据 → 按 system 分派底盘/机械臂。
   由 Receive_data 任务每 2 ms 调一次。 */
void  RC_Judge(void);

/* 按键数据解包 → 切 system / 置舵机动作请求 */
void  RC_Key(void);

/* 摇杆数据解包 → 底盘（直接写 target_rpm）*/
void  RC_chassis(void);

/* 摇杆数据解包 → 机械臂三轴 */
void  RC_Arm(void);

/* 三段式摇杆曲线：-1000~+1000 → -1.0~+1.0（底盘和机械臂共用）*/
float Remote_Control_AxisNorm(int16_t v);

#endif /* REMOTE_CONTROL_H */
